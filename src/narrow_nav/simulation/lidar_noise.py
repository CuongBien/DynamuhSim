"""LiDAR range validation and optional offline noise and dropout."""

import numpy as np

from .lidar_config import LidarConfig


def clean_lidar_ranges(
    raw_ranges_m: np.ndarray, config: LidarConfig
) -> tuple[np.ndarray, np.ndarray]:
    """Keep finite in-range returns and encode invalid rays as zero."""
    if raw_ranges_m.shape != (config.num_rays,):
        raise ValueError(f"expected LiDAR shape {(config.num_rays,)}")
    valid = (
        np.isfinite(raw_ranges_m)
        & (raw_ranges_m >= config.min_range_m)
        & (raw_ranges_m <= config.max_range_m)
    )
    return np.where(valid, raw_ranges_m, 0.0).astype(np.float32), valid


class LidarNoiseModel:
    """Apply range clipping, additive Gaussian noise, and independent ray dropout."""

    def __init__(self, config: LidarConfig) -> None:
        self.config = config
        self._rng: np.random.Generator | None = None

    def reset(self, seed: int) -> None:
        self._rng = np.random.Generator(np.random.PCG64(seed))

    def clean(self, raw_ranges_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return clean_lidar_ranges(raw_ranges_m, self.config)

    def apply(self, clean_ranges_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        cleaned, valid = self.clean(clean_ranges_m)
        cfg = self.config.noise
        if not cfg.enabled:
            return cleaned, valid
        rng = self._rng
        if rng is None:
            raise RuntimeError("reset LiDAR noise before applying augmentation")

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
