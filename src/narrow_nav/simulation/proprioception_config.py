"""Resolved configuration for IMU, wheel encoders, and odometry (engine-independent)."""

from dataclasses import dataclass
from typing import Any

import numpy as np
from omegaconf import DictConfig, OmegaConf

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.observations import SensorPayload
from narrow_nav.core.types import ROBOT_BASE_FRAME
from narrow_nav.core.validation import finite, integer, require_type

IMU_SENSOR_ID = "imu"
IMU_FRAME_ID = "imu_link"
IMU_MODEL_VERSION = "imu_6axis_clean_v1"
IMU_SOURCE = "imu_6axis_ideal"

WHEEL_ENCODER_SENSOR_ID = "wheel_encoder"
WHEEL_ENCODER_FRAME_ID = ROBOT_BASE_FRAME
WHEEL_ENCODER_MODEL_VERSION = "wheel_encoder_clean_v1"
WHEEL_ENCODER_SOURCE = "wheel_encoder_ideal"

ODOMETRY_SENSOR_ID = "odometry"
ODOMETRY_FRAME_ID = "odom"
ODOMETRY_MODEL_VERSION = "mecanum_ekf_odom_clean_v1"
ODOMETRY_PAYLOAD_SIZE = 24  # pose[3] + twist[3] + pose_cov[9] + twist_cov[9]


@dataclass(frozen=True, slots=True)
class ImuNoiseConfig:
    enabled: bool
    accel_sigma_mps2: float
    gyro_sigma_radps: float
    accel_bias_init_sigma_mps2: float = 0.0
    gyro_bias_init_sigma_radps: float = 0.0
    accel_bias_walk_sigma: float = 0.0
    gyro_bias_walk_sigma: float = 0.0

    def __post_init__(self) -> None:
        require_type(self.enabled, bool, "imu.noise.enabled")
        for name in (
            "accel_sigma_mps2",
            "gyro_sigma_radps",
            "accel_bias_init_sigma_mps2",
            "gyro_bias_init_sigma_radps",
            "accel_bias_walk_sigma",
            "gyro_bias_walk_sigma",
        ):
            if finite(getattr(self, name), f"imu.noise.{name}") < 0:
                raise ConfigurationError(f"imu.noise.{name} must be nonnegative")


@dataclass(frozen=True, slots=True)
class ImuConfig:
    schema_version: int
    id: str
    period_ns: int
    noise: ImuNoiseConfig
    gravity_convention: str = "specific_force_plus_z_up"
    latency_ns: int = 0
    stale_after_ns: int | None = None

    def __post_init__(self) -> None:
        if integer(self.schema_version, "imu.schema_version") != 1:
            raise ConfigurationError("imu profile requires schema_version=1")
        if not require_type(self.id, str, "imu.id").strip():
            raise ConfigurationError("imu.id must be nonempty")
        if self.gravity_convention != "specific_force_plus_z_up":
            raise ConfigurationError(
                f"unsupported IMU gravity_convention {self.gravity_convention!r}"
            )
        integer(self.period_ns, "imu.period_ns", minimum=1)
        integer(self.latency_ns, "imu.latency_ns", minimum=0)
        if self.stale_after_ns is not None:
            integer(self.stale_after_ns, "imu.stale_after_ns", minimum=1)


@dataclass(frozen=True, slots=True)
class WheelEncoderNoiseConfig:
    enabled: bool
    angular_velocity_sigma_radps: float
    slip_scale_min: float = 0.02
    slip_scale_max: float = 0.05
    slip_jitter_sigma: float = 0.005

    def __post_init__(self) -> None:
        require_type(self.enabled, bool, "wheel_encoder.noise.enabled")
        if (
            finite(
                self.angular_velocity_sigma_radps,
                "wheel_encoder.noise.angular_velocity_sigma_radps",
            )
            < 0
        ):
            raise ConfigurationError("angular_velocity_sigma_radps must be nonnegative")
        smin = finite(self.slip_scale_min, "slip_scale_min")
        smax = finite(self.slip_scale_max, "slip_scale_max")
        if not 0 <= smin <= smax < 0.5:
            raise ConfigurationError("slip_scale bounds must satisfy 0 <= min <= max < 0.5")
        if finite(self.slip_jitter_sigma, "slip_jitter_sigma") < 0:
            raise ConfigurationError("slip_jitter_sigma must be nonnegative")


@dataclass(frozen=True, slots=True)
class WheelEncoderConfig:
    schema_version: int
    id: str
    period_ns: int
    noise: WheelEncoderNoiseConfig
    latency_ns: int = 0
    stale_after_ns: int | None = None

    def __post_init__(self) -> None:
        if integer(self.schema_version, "wheel_encoder.schema_version") != 1:
            raise ConfigurationError("wheel_encoder profile requires schema_version=1")
        if not require_type(self.id, str, "wheel_encoder.id").strip():
            raise ConfigurationError("wheel_encoder.id must be nonempty")
        integer(self.period_ns, "wheel_encoder.period_ns", minimum=1)
        integer(self.latency_ns, "wheel_encoder.latency_ns", minimum=0)
        if self.stale_after_ns is not None:
            integer(self.stale_after_ns, "wheel_encoder.stale_after_ns", minimum=1)


@dataclass(frozen=True, slots=True)
class OdometryConfig:
    schema_version: int
    id: str
    period_ns: int
    fuse_imu_gyro: bool = True
    min_linear_process_sigma_mps: float = 0.005
    min_angular_process_sigma_radps: float = 0.005
    latency_ns: int = 0
    stale_after_ns: int | None = None

    def __post_init__(self) -> None:
        if integer(self.schema_version, "odometry.schema_version") != 1:
            raise ConfigurationError("odometry profile requires schema_version=1")
        if not require_type(self.id, str, "odometry.id").strip():
            raise ConfigurationError("odometry.id must be nonempty")
        integer(self.period_ns, "odometry.period_ns", minimum=1)
        require_type(self.fuse_imu_gyro, bool, "odometry.fuse_imu_gyro")
        if finite(self.min_linear_process_sigma_mps, "min_linear_process_sigma_mps") <= 0:
            raise ConfigurationError("min_linear_process_sigma_mps must be positive")
        if (
            finite(
                self.min_angular_process_sigma_radps,
                "min_angular_process_sigma_radps",
            )
            <= 0
        ):
            raise ConfigurationError("min_angular_process_sigma_radps must be positive")
        integer(self.latency_ns, "odometry.latency_ns", minimum=0)
        if self.stale_after_ns is not None:
            integer(self.stale_after_ns, "odometry.stale_after_ns", minimum=1)


def _sensors_dict(config: DictConfig) -> dict[str, Any] | None:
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
    return raw


def imu_from_config(config: DictConfig) -> ImuConfig | None:
    raw = _sensors_dict(config)
    if raw is None or raw.get("imu") is None:
        return None
    fields = dict(raw["imu"])
    fields.setdefault("schema_version", raw.get("schema_version", 1))
    try:
        period_ns = fields.pop(
            "period_ns",
            config.simulation.get("observation_dt_ns", config.simulation.control_dt_ns),
        )
        profile = ImuConfig(
            **{
                **fields,
                "period_ns": period_ns,
                "noise": ImuNoiseConfig(**fields["noise"]),
            }
        )
    except (KeyError, TypeError) as exc:
        raise ConfigurationError(f"invalid IMU profile: {exc}") from exc
    if profile.noise.enabled:
        raise ConfigurationError("IMU capture requires imu.noise.enabled=false")
    if profile.period_ns % int(config.simulation.physics_dt_ns) != 0:
        raise ConfigurationError("imu period_ns must be divisible by physics_dt_ns")
    if config.robots.get("id") != "mecanum_robot":
        raise ConfigurationError("IMU sensor requires robots=mecanum_robot")
    if IMU_SENSOR_ID not in config.simulation.get("observation_sensors", ()):
        raise ConfigurationError("IMU sensor requires imu in observation_sensors")
    return profile


def wheel_encoder_from_config(config: DictConfig) -> WheelEncoderConfig | None:
    raw = _sensors_dict(config)
    if raw is None or raw.get("wheel_encoder") is None:
        return None
    fields = dict(raw["wheel_encoder"])
    fields.setdefault("schema_version", raw.get("schema_version", 1))
    try:
        period_ns = fields.pop(
            "period_ns",
            config.simulation.get("observation_dt_ns", config.simulation.control_dt_ns),
        )
        profile = WheelEncoderConfig(
            **{
                **fields,
                "period_ns": period_ns,
                "noise": WheelEncoderNoiseConfig(**fields["noise"]),
            }
        )
    except (KeyError, TypeError) as exc:
        raise ConfigurationError(f"invalid wheel_encoder profile: {exc}") from exc
    if profile.noise.enabled:
        raise ConfigurationError(
            "Wheel encoder capture requires wheel_encoder.noise.enabled=false"
        )
    if profile.period_ns % int(config.simulation.physics_dt_ns) != 0:
        raise ConfigurationError(
            "wheel_encoder period_ns must be divisible by physics_dt_ns"
        )
    if WHEEL_ENCODER_SENSOR_ID not in config.simulation.get("observation_sensors", ()):
        raise ConfigurationError(
            "wheel_encoder sensor requires wheel_encoder in observation_sensors"
        )
    return profile


def odometry_from_config(config: DictConfig) -> OdometryConfig | None:
    raw = _sensors_dict(config)
    if raw is None or raw.get("odometry") is None:
        return None
    fields = dict(raw["odometry"])
    fields.setdefault("schema_version", raw.get("schema_version", 1))
    try:
        period_ns = fields.pop(
            "period_ns",
            config.simulation.get("observation_dt_ns", config.simulation.control_dt_ns),
        )
        profile = OdometryConfig(**{**fields, "period_ns": period_ns})
    except (KeyError, TypeError) as exc:
        raise ConfigurationError(f"invalid odometry profile: {exc}") from exc
    if profile.period_ns % int(config.simulation.physics_dt_ns) != 0:
        raise ConfigurationError(
            "odometry period_ns must be divisible by physics_dt_ns"
        )
    if ODOMETRY_SENSOR_ID not in config.simulation.get("observation_sensors", ()):
        raise ConfigurationError(
            "odometry sensor requires odometry in observation_sensors"
        )
    if wheel_encoder_from_config(config) is None:
        raise ConfigurationError(
            "odometry requires wheel_encoder to be configured (no GT pose shortcut)"
        )
    if profile.fuse_imu_gyro and imu_from_config(config) is None:
        raise ConfigurationError(
            "odometry with fuse_imu_gyro=true requires imu to be configured"
        )
    return profile


def parse_odometry_payload(payload: SensorPayload) -> dict[str, Any]:
    """Decode a 24-float odometry payload into pose, twist, and 3x3 covariances."""
    if payload.shape != (ODOMETRY_PAYLOAD_SIZE,):
        raise ValueError(f"expected odometry payload shape ({ODOMETRY_PAYLOAD_SIZE},)")
    arr = np.asarray(payload.values, dtype=np.float64)
    return {
        "pose_est_odom": arr[0:3].copy(),
        "twist_est_base": arr[3:6].copy(),
        "pose_covariance": arr[6:15].reshape(3, 3).copy(),
        "twist_covariance": arr[15:24].reshape(3, 3).copy(),
    }
