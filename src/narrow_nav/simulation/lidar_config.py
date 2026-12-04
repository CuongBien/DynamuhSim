"""Resolved 2D LiDAR sensor configuration, without renderer or MuJoCo dependencies."""

from dataclasses import dataclass
from math import pi

from omegaconf import DictConfig, OmegaConf

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.validation import finite, integer, positive, require_type

LIDAR_SENSOR_ID = "lidar"
LIDAR_FRAME_ID = "base_scan"
LIDAR_MODEL_VERSION = "lidar_2d_raycast_clean_v1"
LIDAR_SOURCE = "lidar_2d_ideal"


@dataclass(frozen=True, slots=True)
class LidarNoiseConfig:
    enabled: bool
    range_sigma_m: float
    dropout_probability: float

    def __post_init__(self) -> None:
        require_type(self.enabled, bool, "lidar.noise.enabled")
        if finite(self.range_sigma_m, "lidar.noise.range_sigma_m") < 0:
            raise ConfigurationError("lidar range_sigma_m must be nonnegative")
        if not 0 <= finite(
            self.dropout_probability, "lidar.noise.dropout_probability"
        ) <= 1:
            raise ConfigurationError("lidar dropout_probability must be in [0, 1]")


@dataclass(frozen=True, slots=True)
class LidarConfig:
    schema_version: int
    id: str
    hardware_reference: str
    num_rays: int
    angle_min_rad: float
    angle_increment_rad: float
    min_range_m: float
    max_range_m: float
    period_ns: int
    noise: LidarNoiseConfig
    latency_ns: int = 0
    stale_after_ns: int | None = None
    exclude_robot_self_geoms: bool = False
    mask_robot_self_hits: bool = True
    sample_rate_hz: int = 5000
    range_resolution_m: float = 0.015
    ranging_accuracy_m: float = 0.030
    hardware_max_range_m: float = 12.0

    def __post_init__(self) -> None:
        if integer(self.schema_version, "lidar.schema_version") != 1:
            raise ConfigurationError("lidar profile requires schema_version=1")
        if not require_type(self.id, str, "lidar.id").strip():
            raise ConfigurationError("lidar.id must be nonempty")
        if not require_type(
            self.hardware_reference, str, "lidar.hardware_reference"
        ).strip():
            raise ConfigurationError("lidar.hardware_reference must document provenance")
        integer(self.num_rays, "lidar.num_rays", minimum=1)
        finite(self.angle_min_rad, "lidar.angle_min_rad")
        positive(self.angle_increment_rad, "lidar.angle_increment_rad")
        if self.num_rays * self.angle_increment_rad > 2 * pi + 1e-6:
            raise ConfigurationError("lidar angular span cannot exceed 2*pi rad")
        positive(self.min_range_m, "lidar.min_range_m")
        positive(self.max_range_m, "lidar.max_range_m")
        if self.min_range_m >= self.max_range_m:
            raise ConfigurationError("lidar min_range_m must be below max_range_m")
        integer(self.period_ns, "lidar.period_ns", minimum=1)
        integer(self.latency_ns, "lidar.latency_ns", minimum=0)
        if self.stale_after_ns is not None:
            integer(self.stale_after_ns, "lidar.stale_after_ns", minimum=1)
        require_type(
            self.exclude_robot_self_geoms, bool, "lidar.exclude_robot_self_geoms"
        )
        require_type(
            self.mask_robot_self_hits, bool, "lidar.mask_robot_self_hits"
        )
        integer(self.sample_rate_hz, "lidar.sample_rate_hz", minimum=1)
        positive(self.range_resolution_m, "lidar.range_resolution_m")
        positive(self.ranging_accuracy_m, "lidar.ranging_accuracy_m")
        positive(self.hardware_max_range_m, "lidar.hardware_max_range_m")
        if self.max_range_m > self.hardware_max_range_m + 1e-9:
            raise ConfigurationError(
                "lidar max_range_m cannot exceed hardware_max_range_m"
            )


def lidar_from_config(config: DictConfig) -> LidarConfig | None:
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
    if "lidar" in raw:
        if raw["lidar"] is None:
            return None
        fields = dict(raw["lidar"])
        fields.setdefault("schema_version", raw.get("schema_version", 1))
    else:
        return None
    try:
        period_ns = fields.pop(
            "period_ns",
            config.simulation.get("observation_dt_ns", config.simulation.control_dt_ns),
        )
        lidar = LidarConfig(
            **{
                **fields,
                "period_ns": period_ns,
                "noise": LidarNoiseConfig(**fields["noise"]),
            }
        )
    except (KeyError, TypeError) as exc:
        raise ConfigurationError(f"invalid LiDAR profile: {exc}") from exc
    if lidar.noise.enabled:
        raise ConfigurationError("LiDAR capture requires lidar.noise.enabled=false")
    physics_dt_ns = int(config.simulation.physics_dt_ns)
    if lidar.period_ns % physics_dt_ns != 0:
        raise ConfigurationError("lidar period_ns must be divisible by physics_dt_ns")
    if config.robots.get("id") != "mecanum_robot":
        raise ConfigurationError("LiDAR sensor requires robots=mecanum_robot")
    if LIDAR_SENSOR_ID not in config.simulation.get("observation_sensors", ()):
        raise ConfigurationError("LiDAR sensor requires lidar in observation_sensors")
    return lidar
