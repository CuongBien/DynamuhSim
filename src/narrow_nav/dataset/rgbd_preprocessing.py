"""Shared RGB-D model preprocessing for recorded captures and robot inference."""

from dataclasses import dataclass
from json import loads
from pathlib import Path

import numpy as np
from omegaconf import OmegaConf

from narrow_nav.core.seed import derive_seed
from narrow_nav.core.validation import finite, integer, positive
from narrow_nav.simulation.d435i_noise import D435iNoiseModel
from narrow_nav.simulation.depth_config import (
    D435iNoiseConfig,
    DepthCalibration,
    DepthOutputConfig,
    RgbCalibration,
    depth_range_mask,
)
from narrow_nav.simulation.rgbd_archive import DEPTH_UNIT_M, depth_units_to_metres


@dataclass(frozen=True, slots=True)
class RgbdPreprocessingConfig:
    """Model input shape is declarative. Only geometry configures resampling."""

    geometry: DepthOutputConfig | None
    depth_range_m: tuple[float, float]
    rgb_scale: float
    depth_scale_m: float
    rgb_sigma: float
    depth_noise: D435iNoiseConfig | None
    model_image_shape: tuple[int, int] | None = None

    def __post_init__(self) -> None:
        if self.model_image_shape is not None:
            height, width = self.model_image_shape
            integer(height, "model image height", minimum=1)
            integer(width, "model image width", minimum=1)
        low, high = self.depth_range_m
        if not positive(low, "minimum depth") < positive(high, "maximum depth"):
            raise ValueError("RGB-D depth_range_m bounds must increase")
        positive(self.rgb_scale, "RGB normalization scale")
        positive(self.depth_scale_m, "Depth normalization scale")
        if finite(self.rgb_sigma, "RGB augmentation sigma") < 0:
            raise ValueError("RGB augmentation sigma must be nonnegative")


def load_rgbd_preprocessing_config(path: Path) -> RgbdPreprocessingConfig:
    config = OmegaConf.to_container(OmegaConf.load(path), resolve=True)
    if integer(config["schema_version"], "RGB-D preprocessing schema") != 1:
        raise ValueError("unsupported RGB-D preprocessing schema")
    geometry = config["geometry"]
    noise = config["augmentation"]["depth"]
    model_image_shape = config.get("model_image_shape")
    return RgbdPreprocessingConfig(
        geometry=DepthOutputConfig(**geometry) if geometry is not None else None,
        depth_range_m=tuple(config["depth_range_m"]),
        **config["normalization"],
        rgb_sigma=config["augmentation"]["rgb_sigma"],
        depth_noise=D435iNoiseConfig(**noise) if noise is not None else None,
        model_image_shape=tuple(model_image_shape)
        if model_image_shape is not None
        else None,
    )


@dataclass(frozen=True, slots=True)
class ModelRgbdFrame:
    """HWC float32 RGB, scaled float32 Depth, and Boolean Depth validity."""

    rgb: np.ndarray
    depth: np.ndarray
    valid_mask: np.ndarray


class RgbdPreprocessor:
    """Precompute one geometric transform and use it for both train and inference."""

    def __init__(
        self,
        config: RgbdPreprocessingConfig,
        depth_calibration: DepthCalibration,
        rgb_calibration: RgbCalibration,
    ) -> None:
        self.config = config
        self._shape = (depth_calibration.height, depth_calibration.width)
        if (rgb_calibration.height, rgb_calibration.width) != self._shape:
            raise ValueError("expected RGB and Depth at the same native dimensions")
        geometry = config.geometry
        self._indices = (
            geometry.sampling_indices(depth_calibration) if geometry else np.s_[:, :]
        )
        self.depth_calibration = (
            geometry.transform_calibration(depth_calibration)
            if geometry
            else depth_calibration
        )
        self.rgb_calibration = (
            geometry.transform_calibration(rgb_calibration)
            if geometry
            else rgb_calibration
        )
        self._rgb_rng: np.random.Generator | None = None
        self._depth_noise = (
            D435iNoiseModel(depth_calibration, config.depth_noise)
            if config.depth_noise is not None and config.depth_noise.enabled
            else None
        )

    @classmethod
    def from_manifest(
        cls, config: RgbdPreprocessingConfig, manifest_path: Path
    ) -> "RgbdPreprocessor":
        """Load native pinholes and the unchanged RGB-to-Depth extrinsics."""
        profile = loads(manifest_path.read_text())["depth_stream"]["profile"]
        rgb = profile.get("rgb")
        if rgb is None or profile.get("output") is not None:
            raise ValueError("RGB-D preprocessing requires a native paired archive")
        rgb = dict(rgb)
        rgb["translation_to_depth_m"] = tuple(rgb["translation_to_depth_m"])
        rgb["rotation_to_depth"] = tuple(map(tuple, rgb["rotation_to_depth"]))
        return cls(
            config, DepthCalibration(**profile["calibration"]), RgbCalibration(**rgb)
        )

    def reset_training(self, seed: int) -> None:
        """Start an independent augmentation sequence for a training episode."""
        if self.config.rgb_sigma > 0:
            self._rgb_rng = np.random.default_rng(
                derive_seed(seed, "sensor", "sensor.rgb")
            )
        if self._depth_noise is not None:
            self._depth_noise.reset(derive_seed(seed, "sensor", "sensor.depth"))

    def prepare_for_inference(
        self,
        rgb: np.ndarray,
        depth: np.ndarray,
        valid_mask: np.ndarray | None = None,
        *,
        depth_unit_m: float = DEPTH_UNIT_M,
    ) -> ModelRgbdFrame:
        """Apply model geometry and normalization to rectified robot or recorded frames."""
        metres, valid = self._metric_depth(rgb, depth, valid_mask, depth_unit_m)
        return self._transform(rgb, metres, valid)

    def prepare_for_training(
        self,
        rgb: np.ndarray,
        depth: np.ndarray,
        valid_mask: np.ndarray | None = None,
        *,
        depth_unit_m: float = DEPTH_UNIT_M,
    ) -> ModelRgbdFrame:
        """Apply configured training augmentation before the shared model transform."""
        metres, valid = self._metric_depth(rgb, depth, valid_mask, depth_unit_m)
        if self._depth_noise is not None:
            metres, valid = self._depth_noise.apply(metres)
            valid &= depth_range_mask(metres, *self.config.depth_range_m)
        if self.config.rgb_sigma > 0:
            if self._rgb_rng is None:
                raise RuntimeError(
                    "call reset_training before applying RGB augmentation"
                )
            rgb = np.clip(
                rgb + self._rgb_rng.normal(0, self.config.rgb_sigma, rgb.shape), 0, 255
            )
        return self._transform(rgb, metres, valid)

    def _metric_depth(
        self,
        rgb: np.ndarray,
        depth: np.ndarray,
        valid_mask: np.ndarray | None,
        depth_unit_m: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        if rgb.dtype != np.uint8 or rgb.shape != (*self._shape, 3):
            raise ValueError("expected native HWC uint8 RGB")
        if depth.shape != self._shape or depth.dtype not in (np.uint16, np.float32):
            raise ValueError(
                "expected native uint16 sensor units or float32 metric Depth"
            )
        metres = (
            depth_units_to_metres(depth, depth_unit_m)
            if depth.dtype == np.uint16
            else depth
        )
        valid = depth_range_mask(metres, *self.config.depth_range_m)
        if valid_mask is not None:
            if valid_mask.shape != self._shape or valid_mask.dtype != np.bool_:
                raise ValueError("expected a native Boolean Depth mask")
            valid &= valid_mask
        return np.where(valid, metres, np.float32(0)), valid

    def _transform(
        self, rgb: np.ndarray, metres: np.ndarray, valid: np.ndarray
    ) -> ModelRgbdFrame:
        mask = valid[self._indices].copy()
        depth = np.where(
            mask, metres[self._indices] / self.config.depth_scale_m, np.float32(0)
        )
        return ModelRgbdFrame(
            rgb[self._indices].astype(np.float32) / self.config.rgb_scale, depth, mask
        )
