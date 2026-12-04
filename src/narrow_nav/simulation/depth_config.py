"""Resolved camera geometry and model parameters, without renderer dependencies."""

from dataclasses import dataclass, replace
from math import cos, radians, sin
from typing import TypeVar

import numpy as np
from omegaconf import DictConfig, OmegaConf

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.types import NS_PER_SECOND
from narrow_nav.core.validation import finite, integer, positive, require_type

DEPTH_SENSOR_ID = "depth"
DEPTH_FRAME_ID = "depth_optical"
RGB_FRAME_ID = "rgb_optical"
DEPTH_MODEL_VERSION = "d435i_native_rgbd_clean_v1"
DEPTH_SOURCE = "d435i_ideal"
DEPTH_OPTICAL_OFFSET_XY_M = (0.0, 0.0)
DEFAULT_DEPTH_UPWARD_PITCH_DEG = 5.0


def depth_optical_rotation(upward_pitch_deg: float) -> tuple[tuple[float, ...], ...]:
    """Rotate optical right, down, forward into robot forward, left, up."""
    angle = radians(upward_pitch_deg)
    c, s = cos(angle), sin(angle)
    return ((0.0, s, c), (-1.0, 0.0, 0.0), (0.0, -c, s))


@dataclass(frozen=True, slots=True)
class PinholeCalibration:
    source: str
    width: int
    height: int
    fx_px: float
    fy_px: float
    cx_px: float
    cy_px: float

    def __post_init__(self) -> None:
        if not require_type(self.source, str, "calibration.source").strip():
            raise ConfigurationError("calibration.source must identify the calibration")
        for name in ("width", "height"):
            integer(getattr(self, name), name, minimum=2)
        for name in ("fx_px", "fy_px"):
            positive(getattr(self, name), name)
        if not (
            0 <= finite(self.cx_px, "cx_px") < self.width
            and 0 <= finite(self.cy_px, "cy_px") < self.height
        ):
            raise ConfigurationError("principal point must lie inside the depth image")


@dataclass(frozen=True, slots=True)
class DepthCalibration(PinholeCalibration):
    baseline_m: float

    def __post_init__(self) -> None:
        PinholeCalibration.__post_init__(self)
        positive(self.baseline_m, "baseline_m")


@dataclass(frozen=True, slots=True)
class RgbCalibration(PinholeCalibration):
    """Rectified D435i colour camera pose in the depth optical frame."""

    translation_to_depth_m: tuple[float, float, float]
    rotation_to_depth: tuple[tuple[float, float, float], ...]

    def __post_init__(self) -> None:
        PinholeCalibration.__post_init__(self)
        if len(self.translation_to_depth_m) != 3:
            raise ConfigurationError("RGB translation to Depth must contain 3 values")
        for value in self.translation_to_depth_m:
            finite(value, "RGB translation to Depth")
        if len(self.rotation_to_depth) != 3 or any(
            len(row) != 3 for row in self.rotation_to_depth
        ):
            raise ConfigurationError("RGB rotation to Depth must be 3x3")
        rotation = np.array(
            [
                [finite(v, "RGB rotation to Depth") for v in row]
                for row in self.rotation_to_depth
            ]
        )
        if not np.allclose(rotation.T @ rotation, np.eye(3), atol=5e-6, rtol=0) or (
            np.linalg.det(rotation) <= 0
        ):
            raise ConfigurationError("RGB rotation to Depth must be a proper rotation")


Calibration = TypeVar("Calibration", bound=PinholeCalibration)


@dataclass(frozen=True, slots=True)
class DepthOutputConfig:
    """Deterministic crop and nearest-neighbour resize for model inputs."""

    width: int
    height: int
    mode: str = "center_crop_nearest"

    def __post_init__(self) -> None:
        integer(self.width, "output.width", minimum=2)
        integer(self.height, "output.height", minimum=2)
        if self.mode not in ("center_crop_nearest", "resize_nearest"):
            raise ConfigurationError(f"unsupported depth output mode {self.mode!r}")

    def crop_and_scale(
        self, calibration: PinholeCalibration
    ) -> tuple[int, int, int, int, float, float]:
        """Return the source rectangle and the horizontal and vertical scales."""
        src_w, src_h = calibration.width, calibration.height
        target_aspect = self.width / self.height
        src_aspect = src_w / src_h
        if self.mode == "resize_nearest":
            crop_w, crop_h = src_w, src_h
        elif src_aspect >= target_aspect:
            crop_h = src_h
            crop_w = round(src_h * target_aspect)
        else:
            crop_w = src_w
            crop_h = round(src_w / target_aspect)
        if crop_w < self.width or crop_h < self.height:
            raise ConfigurationError(
                "depth output dimensions cannot exceed native cropped resolution"
            )
        crop_x0 = (src_w - crop_w) // 2
        crop_y0 = (src_h - crop_h) // 2
        scale_x = self.width / crop_w
        scale_y = self.height / crop_h
        return crop_x0, crop_y0, crop_w, crop_h, scale_x, scale_y

    def transform_calibration(self, calibration: Calibration) -> Calibration:
        """Update pinhole intrinsics while retaining the camera's extrinsics."""
        crop_x0, crop_y0, _, _, scale_x, scale_y = self.crop_and_scale(calibration)
        return replace(
            calibration,
            source=f"{calibration.source}#output:{self.width}x{self.height}:{self.mode}",
            width=self.width,
            height=self.height,
            fx_px=calibration.fx_px * scale_x,
            fy_px=calibration.fy_px * scale_y,
            cx_px=(calibration.cx_px - crop_x0 + 0.5) * scale_x - 0.5,
            cy_px=(calibration.cy_px - crop_y0 + 0.5) * scale_y - 0.5,
        )

    def sampling_indices(
        self, calibration: PinholeCalibration
    ) -> tuple[np.ndarray, np.ndarray]:
        """Map output pixel centres to nearest source pixels."""
        x0, y0, width, height, sx, sy = self.crop_and_scale(calibration)
        rows = y0 + np.floor((np.arange(self.height) + 0.5) / sy).astype(np.intp)
        cols = x0 + np.floor((np.arange(self.width) + 0.5) / sx).astype(np.intp)
        return np.ix_(rows.clip(y0, y0 + height - 1), cols.clip(x0, x0 + width - 1))


def depth_range_mask(
    depth_m: np.ndarray, min_depth_m: float, max_depth_m: float
) -> np.ndarray:
    """Select finite axial depths inside the configured camera range."""
    return np.isfinite(depth_m) & (depth_m >= min_depth_m) & (depth_m <= max_depth_m)


@dataclass(frozen=True, slots=True)
class D435iNoiseConfig:
    enabled: bool
    min_depth_m: float
    max_depth_m: float
    disparity_step_px: float
    depth_unit_m: float
    disparity_sigma_px: float
    edge_threshold_px: float
    edge_dropout_probability: float
    edge_mismatch_probability: float
    hole_tile_px: int
    hole_probability: float
    temporal_sigma_px: float
    temporal_correlation: float

    def __post_init__(self) -> None:
        require_type(self.enabled, bool, "noise.enabled")
        for name in (
            "min_depth_m",
            "max_depth_m",
            "disparity_step_px",
            "depth_unit_m",
            "edge_threshold_px",
        ):
            positive(getattr(self, name), name)
        if (
            not self.depth_unit_m
            <= self.min_depth_m
            < self.max_depth_m
            <= 65535 * self.depth_unit_m
        ):
            raise ConfigurationError("depth range must fit nonzero Z16 depth units")
        for name in ("disparity_sigma_px", "temporal_sigma_px"):
            if finite(getattr(self, name), name) < 0:
                raise ConfigurationError(f"{name} must be nonnegative")
        for name in (
            "edge_dropout_probability",
            "edge_mismatch_probability",
            "hole_probability",
        ):
            if not 0 <= finite(getattr(self, name), name) <= 1:
                raise ConfigurationError(f"{name} must be between 0 and 1")
        if self.edge_dropout_probability + self.edge_mismatch_probability > 1:
            raise ConfigurationError("edge probabilities must sum to at most 1")
        if not 0 <= finite(self.temporal_correlation, "temporal_correlation") < 1:
            raise ConfigurationError("temporal_correlation must be in [0, 1)")
        integer(self.hole_tile_px, "hole_tile_px", minimum=1)


@dataclass(frozen=True, slots=True)
class DepthCameraConfig:
    schema_version: int
    id: str
    calibration: DepthCalibration
    noise: D435iNoiseConfig
    period_ns: int | None
    latency_ns: int = 0
    stale_after_ns: int | None = None
    output: DepthOutputConfig | None = None
    capture_fps: int | None = None
    upward_pitch_deg: float = DEFAULT_DEPTH_UPWARD_PITCH_DEG
    rgb: RgbCalibration | None = None

    def __post_init__(self) -> None:
        if integer(
            self.schema_version, "sensors.schema_version"
        ) != 1 or self.id not in (
            "d435i",
            "d435i_p22",
            "d435i_vga",
        ):
            raise ConfigurationError("expected D435i sensor profile schema version 1")
        if self.noise.enabled:
            raise ConfigurationError(
                "D435i capture requires noise.enabled=false. Apply noise during training."
            )
        if (self.period_ns is None) == (self.capture_fps is None):
            raise ConfigurationError(
                "set exactly one of depth period_ns and capture_fps"
            )
        if self.period_ns is not None:
            integer(self.period_ns, "depth capture period", minimum=1)
        else:
            integer(self.capture_fps, "depth capture_fps", minimum=1)
        if not -90.0 < finite(self.upward_pitch_deg, "depth upward_pitch_deg") < 90.0:
            raise ConfigurationError(
                "depth upward_pitch_deg must be between -90 and 90"
            )
        integer(self.latency_ns, "depth latency_ns", minimum=0)
        if self.stale_after_ns is not None:
            integer(self.stale_after_ns, "depth stale_after_ns", minimum=1)
        if self.output is not None:
            raise ConfigurationError(
                "D435i capture is native. Configure geometry in RGB-D preprocessing."
            )
        if self.rgb is None:
            raise ConfigurationError("D435i capture requires paired RGB calibration")
        if (self.rgb.width, self.rgb.height) != (
            self.calibration.width,
            self.calibration.height,
        ):
            raise ConfigurationError("D435i RGB and native Depth must share resolution")

    def captures_through(self, time_ns: int) -> int:
        """Count frames due up to a physics boundary, including the reset frame."""
        if time_ns < 0:
            return 0
        if self.capture_fps is not None:
            return time_ns * self.capture_fps // NS_PER_SECOND + 1
        return time_ns // self.period_ns + 1

    def capture_time_ns(self, index: int, physics_dt_ns: int) -> int:
        """Return the first physics boundary at or after the ideal exposure time."""
        if self.capture_fps is None:
            return index * self.period_ns
        fps_step = self.capture_fps * physics_dt_ns
        return (index * NS_PER_SECOND + fps_step - 1) // fps_step * physics_dt_ns

    @property
    def effective_calibration(self) -> DepthCalibration:
        return self.calibration

    @property
    def output_shape(self) -> tuple[int, int]:
        cal = self.effective_calibration
        return (cal.height, cal.width)


def depth_from_config(config: DictConfig) -> DepthCameraConfig | None:
    node = config.get("sensors")
    if node is None:
        return None
    raw = OmegaConf.to_container(
        require_type(node, DictConfig, "sensors"),
        resolve=True,
        throw_on_missing=True,
    )
    if not isinstance(raw, dict):
        raise ConfigurationError("sensors config must be a mapping")
    if "depth" in raw:
        if raw["depth"] is None:
            return None
        fields = dict(raw["depth"])
        fields.setdefault("schema_version", raw.get("schema_version", 1))
    elif "calibration" in raw and "noise" in raw:
        fields = dict(raw)
    else:
        return None
    try:
        output_node = fields.pop("output", None)
        rgb_node = fields.pop("rgb", None)
        if "period_ns" not in fields:
            fields["period_ns"] = (
                config.simulation.get(
                    "observation_dt_ns", config.simulation.control_dt_ns
                )
                if fields.get("capture_fps") is None
                else None
            )
        camera = DepthCameraConfig(
            **{
                **fields,
                "calibration": DepthCalibration(**fields["calibration"]),
                "noise": D435iNoiseConfig(**fields["noise"]),
                "rgb": (
                    RgbCalibration(
                        **{
                            **rgb_node,
                            "translation_to_depth_m": tuple(
                                rgb_node["translation_to_depth_m"]
                            ),
                            "rotation_to_depth": tuple(
                                map(tuple, rgb_node["rotation_to_depth"])
                            ),
                        }
                    )
                    if rgb_node is not None
                    else None
                ),
                "output": (
                    DepthOutputConfig(**output_node)
                    if output_node is not None
                    else None
                ),
            }
        )
    except (KeyError, TypeError) as exc:
        raise ConfigurationError(f"invalid D435i profile: {exc}") from exc
    physics_dt_ns = int(config.simulation.physics_dt_ns)
    if camera.period_ns is not None and camera.period_ns % physics_dt_ns != 0:
        raise ConfigurationError("depth period_ns must be divisible by physics_dt_ns")
    if (
        camera.capture_fps is not None
        and camera.capture_fps * physics_dt_ns > NS_PER_SECOND
    ):
        raise ConfigurationError("depth capture_fps must not exceed the physics rate")
    if config.robots.get("id") != "mecanum_robot":
        raise ConfigurationError("sensors=d435i requires robots=mecanum_robot")
    if DEPTH_SENSOR_ID not in config.simulation.get("observation_sensors", ()):
        raise ConfigurationError("sensors=d435i requires depth in observation_sensors")
    return camera
