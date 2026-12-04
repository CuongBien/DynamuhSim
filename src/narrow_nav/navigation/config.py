"""Typed configuration and validation for the TASK 09.07 MPPI baseline."""

from __future__ import annotations

from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from typing import Any

from omegaconf import OmegaConf

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.types import ROBOT_BASE_FRAME
from narrow_nav.core.validation import finite, integer, positive, require_type
from narrow_nav.simulation.robot_controller import DriveProfile

CRITIC_NAMES: tuple[str, ...] = (
    "goal_progress",
    "path_tracking",
    "heading_alignment",
    "obstacle_cost",
    "dynamic_human_cost",
    "smoothness",
    "wait_progress",
)

# How the wall-clock planning deadline (``max_planning_time_ms``) acts on a plan.
# ``record_only``: measure and record the planning time and whether it exceeded the
# deadline, but never let host load change the command. Required for simulation and
# dataset capture so a fixed seed replays bit-exactly (researcher decision D20).
# ``enforce_wall_clock``: stop the robot when planning overruns the deadline, for
# real-time deployment and explicit latency fallback tests.
PLANNING_DEADLINE_MODES: tuple[str, ...] = ("record_only", "enforce_wall_clock")
DETERMINISTIC_PLANNING_DEADLINE_MODE = "record_only"


@dataclass(frozen=True, slots=True)
class MPPIBaselineConfig:
    """Resolved, immutable configuration for the no-WM Mecanum MPPI baseline."""

    schema_version: int = 1
    profile_id: str = "mppi_baseline_v1"
    config_sha256: str = ""

    # Horizon & timing (unified with World Model 30 steps @ 0.10 s = 3.0 s; no extension).
    control_dt_s: float = 0.05
    model_dt_s: float = 0.10
    horizon_steps: int = 30
    num_samples: int = 128
    num_iterations: int = 1
    temperature: float = 0.55

    # Motion limits & scope policy (D17: no active reverse recovery, no pocket search).
    min_vx_mps: float = 0.0
    max_vx_mps: float = 0.60
    max_vy_mps: float = 0.45
    max_linear_speed_mps: float = 0.60
    max_omega_radps: float = 1.80
    max_linear_acceleration_mps2: float = 1.50
    max_angular_acceleration_radps2: float = 3.00
    wheel_radius_m: float = 0.04
    wheel_separation_m: float = 0.20
    wheelbase_m: float = 0.16
    wheel_speed_limit_radps: float = 32.0
    allow_reverse_recovery: bool = False
    allow_pocket_search: bool = False

    # Sampler parameters.
    sigma_vx_mps: float = 0.24
    sigma_vy_mps: float = 0.26
    sigma_omega_radps: float = 0.55
    smooth_alpha: float = 0.35
    include_structured_candidates: bool = True

    # Local observable costmap parameters.
    costmap_grid_height: int = 64
    costmap_grid_width: int = 64
    costmap_resolution_m: float = 0.075
    robot_radius_m: float = 0.18
    inflation_margin_m: float = 0.050
    soft_inflation_radius_m: float = 0.34
    soft_cost_decay_m: float = 0.10
    use_depth_obstacles: bool = True
    depth_stride: int = 4
    depth_z_min_m: float = 0.14
    depth_z_max_m: float = 1.35
    use_tracked_humans: bool = True
    human_radius_m: float = 0.25

    # Reference path parameters.
    waypoint_spacing_m: float = 0.15
    local_num_points: int = 16
    lookahead_distance_m: float = 1.75
    goal_tolerance_m: float = 0.06
    static_clearance_margin_m: float = 0.05

    # Critic weights (C = 7).
    goal_progress_weight: float = 11.0
    path_tracking_weight: float = 1.2
    heading_alignment_weight: float = 1.2
    obstacle_cost_weight: float = 16.0
    lethal_obstacle_penalty: float = 1200.0
    dynamic_human_cost_weight: float = 22.0
    human_hard_clearance_m: float = 0.07
    human_soft_clearance_m: float = 0.32
    human_lethal_penalty: float = 1500.0
    smoothness_weight: float = 0.45
    lateral_effort_weight: float = 0.20
    wait_progress_weight: float = 0.55

    # Observable safety shield & deadline fallback.
    lidar_stop_clearance_m: float = 0.09
    lidar_direction_cone_rad: float = 0.85
    human_stop_clearance_m: float = 0.07
    human_stop_horizon_s: float = 0.35
    max_planning_time_ms: float = 45.0
    planning_deadline_mode: str = DETERMINISTIC_PLANNING_DEADLINE_MODE
    require_lidar: bool = True
    require_odometry: bool = True

    def __post_init__(self) -> None:
        if integer(self.schema_version, "schema_version") != 1:
            raise ConfigurationError("MPPIBaselineConfig requires schema_version=1")
        if not require_type(self.profile_id, str, "profile_id").strip():
            raise ConfigurationError("profile_id must be nonempty")
        positive(self.control_dt_s, "control_dt_s")
        positive(self.model_dt_s, "model_dt_s")
        integer(self.horizon_steps, "horizon_steps", minimum=2)
        integer(self.num_samples, "num_samples", minimum=8)
        integer(self.num_iterations, "num_iterations", minimum=1)
        positive(self.temperature, "temperature")

        if finite(self.min_vx_mps, "min_vx_mps") < 0.0 and not self.allow_reverse_recovery:
            raise ConfigurationError(
                "min_vx_mps < 0 is forbidden when allow_reverse_recovery is False"
            )
        if self.allow_reverse_recovery:
            raise ConfigurationError(
                "TASK 09.07 baseline forbids active reverse recovery (D17)"
            )
        if self.allow_pocket_search:
            raise ConfigurationError(
                "TASK 09.07 baseline forbids passing-bay/pocket search (D17)"
            )
        positive(self.max_vx_mps, "max_vx_mps")
        positive(self.max_vy_mps, "max_vy_mps")
        positive(self.max_linear_speed_mps, "max_linear_speed_mps")
        if self.min_vx_mps > self.max_vx_mps:
            raise ConfigurationError("min_vx_mps cannot exceed max_vx_mps")
        positive(self.max_omega_radps, "max_omega_radps")
        positive(self.max_linear_acceleration_mps2, "max_linear_acceleration_mps2")
        positive(self.max_angular_acceleration_radps2, "max_angular_acceleration_radps2")
        positive(self.wheel_radius_m, "wheel_radius_m")
        positive(self.wheel_separation_m, "wheel_separation_m")
        positive(self.wheelbase_m, "wheelbase_m")
        positive(self.wheel_speed_limit_radps, "wheel_speed_limit_radps")
        integer(self.costmap_grid_height, "costmap_grid_height", minimum=16)
        integer(self.costmap_grid_width, "costmap_grid_width", minimum=16)
        positive(self.costmap_resolution_m, "costmap_resolution_m")
        integer(self.local_num_points, "local_num_points", minimum=2)
        positive(self.max_planning_time_ms, "max_planning_time_ms")
        if self.planning_deadline_mode not in PLANNING_DEADLINE_MODES:
            raise ConfigurationError(
                f"planning_deadline_mode must be one of {PLANNING_DEADLINE_MODES}, "
                f"got {self.planning_deadline_mode!r}"
            )

    @property
    def horizon_duration_s(self) -> float:
        """Total internal rollout horizon duration (seconds)."""
        return float(self.horizon_steps * self.model_dt_s)

    @property
    def hard_obstacle_radius_m(self) -> float:
        return float(self.robot_radius_m + self.inflation_margin_m)

    def to_drive_profile(self) -> DriveProfile:
        """Build the exact Mecanum ``DriveProfile`` matching runtime actuator limits."""
        return DriveProfile(
            drive="mecanum",
            wheel_radius_m=self.wheel_radius_m,
            wheel_separation_m=self.wheel_separation_m,
            max_linear_speed_mps=self.max_linear_speed_mps,
            max_angular_speed_radps=self.max_omega_radps,
            max_linear_acceleration_mps2=self.max_linear_acceleration_mps2,
            max_angular_acceleration_radps2=self.max_angular_acceleration_radps2,
            wheel_speed_limit_radps=self.wheel_speed_limit_radps,
            wheelbase_m=self.wheelbase_m,
        )

    def horizon_interface_dict(self) -> dict[str, Any]:
        """Explicit horizon contract unified between MPPI and World Model (3.0 s, H=30, dt=0.10 s)."""
        unified = (
            self.horizon_steps == 30
            and abs(self.model_dt_s - 0.10) <= 1e-9
            and abs(self.horizon_duration_s - 3.0) <= 1e-9
        )
        return {
            "control_dt_s": self.control_dt_s,
            "model_dt_s": self.model_dt_s,
            "horizon_steps_H": self.horizon_steps,
            "horizon_duration_s": self.horizon_duration_s,
            "control_steps_per_model_step": self.model_dt_s / self.control_dt_s,
            "num_samples_B": self.num_samples,
            "num_iterations": self.num_iterations,
            "num_critics_C": len(CRITIC_NAMES),
            "critic_names": list(CRITIC_NAMES),
            "local_reference_points_L": self.local_num_points,
            "local_costmap_shape": [self.costmap_grid_height, self.costmap_grid_width],
            "unified_with_world_model": unified,
            "action_sequence_extension_enabled": False,
            "wm_horizon_independent_note": (
                "MPPI and World Model share a unified 3.0 s prediction horizon "
                "(H=30 at model_dt=0.10 s, 10 Hz) with no action-sequence extension; "
                "native robot control_dt=0.05 s (20 Hz)."
            ),
            "scope_policy": {
                "frame_id": ROBOT_BASE_FRAME,
                "min_vx_mps": self.min_vx_mps,
                "max_vx_mps": self.max_vx_mps,
                "max_vy_mps": self.max_vy_mps,
                "max_omega_radps": self.max_omega_radps,
                "allow_reverse_recovery": self.allow_reverse_recovery,
                "allow_pocket_search": self.allow_pocket_search,
                "world_model_enabled": False,
            },
        }


def load_mppi_baseline_config(path: Path) -> MPPIBaselineConfig:
    """Load and validate a versioned MPPI baseline YAML file."""
    raw_bytes = path.read_bytes()
    data = OmegaConf.to_container(
        OmegaConf.load(path), resolve=True, throw_on_missing=True
    )
    if not isinstance(data, dict):
        raise ConfigurationError("MPPI config must be a YAML mapping")
    h = data["horizon"]
    m = data["motion_limits"]
    s = data["sampler"]
    cm = data["costmap"]
    rp = data["reference_path"]
    cr = data["critics"]
    sf = data["safety"]
    return MPPIBaselineConfig(
        schema_version=int(data["schema_version"]),
        profile_id=str(data["profile_id"]),
        config_sha256=sha256(raw_bytes).hexdigest(),
        control_dt_s=float(h["control_dt_s"]),
        model_dt_s=float(h["model_dt_s"]),
        horizon_steps=int(h["horizon_steps"]),
        num_samples=int(h["num_samples"]),
        num_iterations=int(h["num_iterations"]),
        temperature=float(h["temperature"]),
        min_vx_mps=float(m["min_vx_mps"]),
        max_vx_mps=float(m["max_vx_mps"]),
        max_vy_mps=float(m["max_vy_mps"]),
        max_linear_speed_mps=float(m["max_linear_speed_mps"]),
        max_omega_radps=float(m["max_omega_radps"]),
        max_linear_acceleration_mps2=float(m["max_linear_acceleration_mps2"]),
        max_angular_acceleration_radps2=float(m["max_angular_acceleration_radps2"]),
        wheel_radius_m=float(m["wheel_radius_m"]),
        wheel_separation_m=float(m["wheel_separation_m"]),
        wheelbase_m=float(m["wheelbase_m"]),
        wheel_speed_limit_radps=float(m["wheel_speed_limit_radps"]),
        allow_reverse_recovery=bool(m["allow_reverse_recovery"]),
        allow_pocket_search=bool(m["allow_pocket_search"]),
        sigma_vx_mps=float(s["sigma_vx_mps"]),
        sigma_vy_mps=float(s["sigma_vy_mps"]),
        sigma_omega_radps=float(s["sigma_omega_radps"]),
        smooth_alpha=float(s["smooth_alpha"]),
        include_structured_candidates=bool(s["include_structured_candidates"]),
        costmap_grid_height=int(cm["grid_height"]),
        costmap_grid_width=int(cm["grid_width"]),
        costmap_resolution_m=float(cm["resolution_m"]),
        robot_radius_m=float(cm["robot_radius_m"]),
        inflation_margin_m=float(cm["inflation_margin_m"]),
        soft_inflation_radius_m=float(cm["soft_inflation_radius_m"]),
        soft_cost_decay_m=float(cm["soft_cost_decay_m"]),
        use_depth_obstacles=bool(cm["use_depth_obstacles"]),
        depth_stride=int(cm["depth_stride"]),
        depth_z_min_m=float(cm["depth_z_min_m"]),
        depth_z_max_m=float(cm["depth_z_max_m"]),
        use_tracked_humans=bool(cm["use_tracked_humans"]),
        human_radius_m=float(cm["human_radius_m"]),
        waypoint_spacing_m=float(rp["waypoint_spacing_m"]),
        local_num_points=int(rp["local_num_points"]),
        lookahead_distance_m=float(rp["lookahead_distance_m"]),
        goal_tolerance_m=float(rp["goal_tolerance_m"]),
        static_clearance_margin_m=float(rp["static_clearance_margin_m"]),
        goal_progress_weight=float(cr["goal_progress_weight"]),
        path_tracking_weight=float(cr["path_tracking_weight"]),
        heading_alignment_weight=float(cr["heading_alignment_weight"]),
        obstacle_cost_weight=float(cr["obstacle_cost_weight"]),
        lethal_obstacle_penalty=float(cr["lethal_obstacle_penalty"]),
        dynamic_human_cost_weight=float(cr["dynamic_human_cost_weight"]),
        human_hard_clearance_m=float(cr["human_hard_clearance_m"]),
        human_soft_clearance_m=float(cr["human_soft_clearance_m"]),
        human_lethal_penalty=float(cr["human_lethal_penalty"]),
        smoothness_weight=float(cr["smoothness_weight"]),
        lateral_effort_weight=float(cr["lateral_effort_weight"]),
        wait_progress_weight=float(cr["wait_progress_weight"]),
        lidar_stop_clearance_m=float(sf["lidar_stop_clearance_m"]),
        lidar_direction_cone_rad=float(sf["lidar_direction_cone_rad"]),
        human_stop_clearance_m=float(sf["human_stop_clearance_m"]),
        human_stop_horizon_s=float(sf["human_stop_horizon_s"]),
        max_planning_time_ms=float(sf["max_planning_time_ms"]),
        planning_deadline_mode=str(sf["planning_deadline_mode"]),
        require_lidar=bool(sf["require_lidar"]),
        require_odometry=bool(sf["require_odometry"]),
    )
