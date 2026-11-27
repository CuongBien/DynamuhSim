"""Parametric 2D LiDAR range noise and dropout model, independent of MuJoCo."""

import numpy as np

from .lidar_config import LidarConfig


class LidarNoiseModel:
    """Apply range clipping, additive Gaussian noise, and independent ray dropout."""

    def __init__(self, config: LidarConfig) -> None:
        self.config = config
        self._rng: np.random.Generator | None = None

    def reset(self, seed: int) -> None:
        self._rng = np.random.Generator(np.random.PCG64(seed))

    def clean(self, raw_ranges_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Clip noise-free raycast distances to [min_range_m, max_range_m], 0.0 for invalid."""
        if raw_ranges_m.shape != (self.config.num_rays,):
            raise ValueError(f"expected LiDAR shape {(self.config.num_rays,)}")
        valid = (
            np.isfinite(raw_ranges_m)
            & (raw_ranges_m >= self.config.min_range_m)
            & (raw_ranges_m <= self.config.max_range_m)
        )
        cleaned = np.where(valid, raw_ranges_m, np.float32(0.0)).astype(np.float32)
        return cleaned, valid

    def apply(self, clean_ranges_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        cleaned, valid = self.clean(clean_ranges_m)
        cfg = self.config.noise
        if not cfg.enabled:
            return cleaned, valid
        rng = self._rng
        if rng is None:
            raise RuntimeError("reset LiDAR noise before capture")

        noisy = cleaned.astype(np.float64)
        if cfg.range_sigma_m > 0:
            noisy = noisy + rng.normal(0.0, cfg.range_sigma_m, size=noisy.shape)
        if cfg.dropout_probability > 0:
            dropped = rng.random(size=noisy.shape) < cfg.dropout_probability
            valid = valid & ~dropped
        valid = (
            valid
            & np.isfinite(noisy)
            & (noisy >= self.config.min_range_m)
            & (noisy <= self.config.max_range_m)
        )
        measured = np.where(valid, noisy, np.float32(0.0)).astype(np.float32)
        return measured, valid
