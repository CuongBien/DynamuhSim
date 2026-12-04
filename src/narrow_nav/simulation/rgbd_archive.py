"""Engine-independent RGB-D archive encoding and backward-compatible decoding."""

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from narrow_nav.core.validation import positive

from .depth_config import DEPTH_FRAME_ID, RGB_FRAME_ID

RGBD_STORAGE_FORMAT = "narrow_nav_rgbd_npz_v2"
DEPTH_UNIT_M = 0.001
_MAX_DEPTH_MM = np.iinfo(np.uint16).max


def depth_units_to_metres(depth: np.ndarray, unit_m: float) -> np.ndarray:
    """Convert integer sensor counts with a single rounding to float32 metres."""
    return (depth.astype(np.float64) * positive(unit_m, "Depth unit in metres")).astype(
        np.float32
    )


def encode_depth_mm(
    depth_m: np.ndarray, valid_mask: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Round to integer millimetres, invalidating values outside the Z16 range."""
    if (
        depth_m.ndim != 2
        or valid_mask.shape != depth_m.shape
        or valid_mask.dtype != np.bool_
    ):
        raise ValueError("Depth and its mask must share the same image shape")
    millimetres = np.rint(depth_m.astype(np.float64) / DEPTH_UNIT_M)
    valid = valid_mask & np.isfinite(millimetres)
    valid &= (millimetres >= 1) & (millimetres <= _MAX_DEPTH_MM)
    return np.where(valid, millimetres, 0).astype(np.uint16), valid


def decode_depth_arrays(
    arrays: Mapping[str, np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    """Return float32 metres and the stored mask for v2 or legacy v1 NPZ arrays."""
    mask = arrays["valid_mask"]
    if "depth_mm" in arrays:
        depth = arrays["depth_mm"]
        if (
            depth.dtype != np.uint16
            or float(arrays["depth_unit_m"].item()) != DEPTH_UNIT_M
        ):
            raise ValueError("Depth v2 requires uint16 depth_mm in millimetres")
        if not np.array_equal(mask, depth > 0):
            raise ValueError("Depth v2 requires zero precisely at invalid pixels")
        depth_m = depth_units_to_metres(depth, DEPTH_UNIT_M)
    else:
        depth_m = arrays["depth_m"]
        if depth_m.dtype != np.float32:
            raise ValueError("Depth v1 requires float32 depth_m in metres")
    if mask.dtype != np.bool_ or depth_m.ndim != 2 or mask.shape != depth_m.shape:
        raise ValueError("invalid Depth image or mask")
    return depth_m, mask


@dataclass(frozen=True, slots=True)
class RecordedRgbdFrame:
    rgb: np.ndarray
    depth_m: np.ndarray
    valid_mask: np.ndarray
    sample_index: int
    capture_time_ns: int
    available_time_ns: int

    def __post_init__(self) -> None:
        if (
            self.sample_index < 0
            or not 0 <= self.capture_time_ns <= self.available_time_ns
        ):
            raise ValueError("invalid RGB-D sample index or timestamps")


def read_recorded_rgbd(path: Path) -> RecordedRgbdFrame:
    """Read a paired capture from the observations channel without preprocessing."""
    with np.load(path, allow_pickle=False) as arrays:
        if "rgb" not in arrays:
            raise ValueError("recorded RGB-D requires a paired observation with RGB")
        depth_m, mask = decode_depth_arrays(arrays)
        rgb = arrays["rgb"]
        if rgb.dtype != np.uint8 or rgb.shape != (*depth_m.shape, 3):
            raise ValueError("RGB8 must match the native Depth resolution")
        if (
            arrays["frame_id"].item() != DEPTH_FRAME_ID
            or arrays["rgb_frame_id"].item() != RGB_FRAME_ID
        ):
            raise ValueError("recorded RGB-D uses depth_optical and rgb_optical")
        return RecordedRgbdFrame(
            rgb,
            depth_m,
            mask,
            int(arrays["sample_index"].item()),
            int(arrays["capture_time_ns"].item()),
            int(arrays["available_time_ns"].item()),
        )
