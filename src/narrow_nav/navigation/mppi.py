"""Fair no-WM Mecanum MPPI baseline controller with P2.3 trace hooks and safety shield.

Strictly consumes ``PolicyObservationView`` (validated by ``assert_policy_view_clean``)
and an episode-start static reference path in ``odom``. Never imports MuJoCo, never
reads ``GroundTruthState`` or clean sensor frames, never searches passing bays/pockets,
and never performs active reverse recovery (``min_vx_mps = 0.0`` in ``robot_base``).
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from math import hypot
from time import perf_counter
from typing import Any, Literal

import numpy as np

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.errors import ContractError
from narrow_nav.core.geometry import wrap_yaw
from narrow_nav.core.types import ROBOT_BASE_FRAME, Pose2D, Timestamp, Twist2D
from narrow_nav.core.validation import integer, require_type
from narrow_nav.perception.calibration import (
    SensorCalibrationBundle,
    lidar_scan_to_robot_base_xy,
    odom_to_robot_base_xy,
)
from narrow_nav.perception.policy_view import (
    PolicyObservationView,
    assert_policy_view_clean,
)
from narrow_nav.simulation.lidar_config import LIDAR_SENSOR_ID
from narrow_nav.simulation.proprioception_config import (
    ODOMETRY_FRAME_ID,
    ODOMETRY_SENSOR_ID,
)
from narrow_nav.simulation.world_geometry import WorldCollision

from .config import CRITIC_NAMES, MPPIBaselineConfig
from .costmap import LocalCostmap, LocalCostmapBuilder, sample_costmap_points
from .reference_path import (
    ReferencePathOdom,
    build_static_reference_path_odom,
    extract_local_reference,
)

PlanningStatus = Literal["success", "infeasible", "fallback", "error"]
RiskMapHook = Callable[[np.ndarray, PolicyObservationView], np.ndarray]

# With include_structured_candidates, samples 0..6 are fixed structured candidates and sample 7
# is the unperturbed warm-start nominal; samples from this index on are random perturbations.
STRUCTURED_AND_NOMINAL_SAMPLE_COUNT = 8


def _wrap_yaw_array(angles: np.ndarray) -> np.ndarray:
    return (angles + np.pi) % (2.0 * np.pi) - np.pi


def project_mecanum_controls(
    controls: np.ndarray,
    *,
    previous_twist: tuple[float, float, float],
    dt_s: float,
    config: MPPIBaselineConfig,
) -> np.ndarray:
    """Project ``(..., H, 3)`` control sequences onto exact Mecanum velocity, wheel & accel bounds."""
    arr = np.asarray(controls, dtype=np.float64).copy()
    single = arr.ndim == 2
    if single:
        arr = arr[None, :, :]
    if arr.ndim != 3 or arr.shape[2] != 3:
        raise ValueError("controls must have shape (H, 3) or (B, H, 3)")

    # 1. Box constraints (enforces min_vx_mps >= 0.0 -> no active reverse recovery).
    arr[:, :, 0] = np.clip(arr[:, :, 0], config.min_vx_mps, config.max_vx_mps)
    arr[:, :, 1] = np.clip(arr[:, :, 1], -config.max_vy_mps, config.max_vy_mps)
    arr[:, :, 2] = np.clip(arr[:, :, 2], -config.max_omega_radps, config.max_omega_radps)

    # 2. Combined linear speed circle constraint hypot(vx, vy) <= max_linear_speed_mps.
    lin_spd = np.hypot(arr[:, :, 0], arr[:, :, 1])
    lin_scale = np.where(
        lin_spd > config.max_linear_speed_mps,
        config.max_linear_speed_mps / np.maximum(lin_spd, 1e-12),
        1.0,
    )
    arr[:, :, 0] *= lin_scale
    arr[:, :, 1] *= lin_scale

    # 3. Exact 4-wheel Mecanum peak wheel speed limit.
    half_sum = 0.5 * (config.wheelbase_m + config.wheel_separation_m)
    wheel_peak = (
        np.abs(arr[:, :, 0]) + np.abs(arr[:, :, 1]) + np.abs(arr[:, :, 2]) * half_sum
    ) / config.wheel_radius_m
    wheel_scale = np.where(
        wheel_peak > config.wheel_speed_limit_radps,
        config.wheel_speed_limit_radps / np.maximum(wheel_peak, 1e-12),
        1.0,
    )
    arr *= wheel_scale[:, :, None]

    # 4. Sequential acceleration limit along horizon steps.
    lin_budget = config.max_linear_acceleration_mps2 * dt_s
    ang_budget = config.max_angular_acceleration_radps2 * dt_s
    prev = np.broadcast_to(
        np.asarray(previous_twist, dtype=np.float64)[None, :], (arr.shape[0], 3)
    ).copy()
    for h in range(arr.shape[1]):
        dx = arr[:, h, 0] - prev[:, 0]
        dy = arr[:, h, 1] - prev[:, 1]
        dz = arr[:, h, 2] - prev[:, 2]
        d_lin = np.hypot(dx, dy)
        d_ang = np.abs(dz)
        frac_lin = lin_budget / np.maximum(lin_budget, d_lin)
        frac_ang = ang_budget / np.maximum(ang_budget, d_ang)
        frac = np.minimum(frac_lin, frac_ang)
        arr[:, h, 0] = np.clip(
            prev[:, 0] + frac * dx, config.min_vx_mps, config.max_vx_mps
        )
        arr[:, h, 1] = np.clip(
            prev[:, 1] + frac * dy, -config.max_vy_mps, config.max_vy_mps
        )
        arr[:, h, 2] = np.clip(
            prev[:, 2] + frac * dz, -config.max_omega_radps, config.max_omega_radps
        )
        prev = arr[:, h, :]

    return arr[0] if single else arr


def rollout_mecanum_odom(
    initial_pose_odom: tuple[float, float, float] | np.ndarray,
    controls: np.ndarray,
    *,
    dt_s: float,
) -> np.ndarray:
    """Vectorized midpoint (RK2) SE(2) rollout in ``odom`` for ``(H, 3)`` or ``(B, H, 3)``."""
    arr = np.asarray(controls, dtype=np.float64)
    single = arr.ndim == 2
    if single:
        arr = arr[None, :, :]
    b_size, horizon, _ = arr.shape
    states = np.empty((b_size, horizon + 1, 3), dtype=np.float64)
    states[:, 0, 0] = float(initial_pose_odom[0])
    states[:, 0, 1] = float(initial_pose_odom[1])
    states[:, 0, 2] = wrap_yaw(float(initial_pose_odom[2]))

    for h in range(horizon):
        x = states[:, h, 0]
        y = states[:, h, 1]
        yaw = states[:, h, 2]
        vx = arr[:, h, 0]
        vy = arr[:, h, 1]
        wz = arr[:, h, 2]
        yaw_mid = yaw + 0.5 * wz * dt_s
        c = np.cos(yaw_mid)
        s = np.sin(yaw_mid)
        states[:, h + 1, 0] = x + (c * vx - s * vy) * dt_s
        states[:, h + 1, 1] = y + (s * vx + c * vy) * dt_s
        states[:, h + 1, 2] = _wrap_yaw_array(yaw + wz * dt_s)

    return states[0] if single else states


@dataclass(frozen=True, slots=True)
class MPPIIterationSnapshot:
    """Per-iteration optimizer state recorded when ``num_iterations > 1``."""

    iteration_index: int
    sampled_controls: np.ndarray  # (B, H, 3)
    candidate_costs: np.ndarray  # (B,)
    cost_components: np.ndarray  # (B, C)
    candidate_weights: np.ndarray  # (B,)
    optimized_controls: np.ndarray  # (H, 3)


@dataclass(frozen=True, slots=True)
class MPPIPlanResult:
    """Full P2.2/P2.3 planning output and trace hook for one MPPI control cycle."""

    plan_id: str
    planning_timestamp_ns: int
    action_apply_timestamp_ns: int
    control_dt_s: float
    model_dt_s: float
    optimized_controls: np.ndarray  # (H, 3)
    predicted_states: np.ndarray  # (H+1, 3) in odom
    sampled_controls: np.ndarray  # (B, H, 3)
    sampled_trajectories: np.ndarray  # (B, H+1, 3) in odom
    candidate_costs: np.ndarray  # (B,)
    cost_components: np.ndarray  # (B, C)
    critic_names: tuple[str, ...]
    candidate_weights: np.ndarray  # (B,)
    optimized_cost: float | None
    selected_control_sequence: np.ndarray  # (H, 3) post-safety-override
    action_feasibility_mask: np.ndarray  # (B,) observable feasibility mask (P2.2.09)
    cmd_requested: Twist2D  # Raw MPPI optimizer step-0 command
    cmd_filtered: Twist2D  # Post-safety-filter + post-DriveProfile.limit command
    safety_override: bool
    safety_override_reason: str | None
    local_reference_path: np.ndarray  # (L, 3) in odom
    local_costmap: LocalCostmap
    local_goal: np.ndarray  # (3,) in odom
    planning_time_ms: float
    action_valid_mask: bool
    planning_status: PlanningStatus
    state_frame_id: str = ODOMETRY_FRAME_ID
    action_frame_id: str = ROBOT_BASE_FRAME
    channel: str = "policy_observation_only"
    optimizer_executed: bool = True
    iteration_count: int = 1
    iteration_index: int = 0
    iteration_convention: str = "final_iteration_snapshot"
    iteration_traces: tuple[MPPIIterationSnapshot, ...] = ()
    input_max_sensor_available_time_ns: int | None = None
    local_goal_available: bool = True
    temperature: float = 0.55
    # Wall-clock deadline bookkeeping (D20). ``planning_time_ms`` and this flag are host
    # measurements for reporting; under ``record_only`` they never change the command.
    planning_deadline_mode: str = "record_only"
    planning_deadline_exceeded: bool = False

    def to_robot_action(self, entity_id: str, tick: int) -> RobotAction:
        return RobotAction(
            entity_id=entity_id,
            velocity=self.cmd_filtered,
            timestamp=Timestamp(tick=tick, time_ns=self.action_apply_timestamp_ns),
        )

    def to_summary_dict(self) -> dict[str, Any]:
        """Lightweight JSON-serializable summary of this planning cycle."""
        return {
            "plan_id": self.plan_id,
            "planning_timestamp_ns": self.planning_timestamp_ns,
            "action_apply_timestamp_ns": self.action_apply_timestamp_ns,
            "control_dt_s": self.control_dt_s,
            "model_dt_s": self.model_dt_s,
            "horizon_steps": int(self.optimized_controls.shape[0]),
            "num_samples": int(self.sampled_controls.shape[0]),
            "critic_names": list(self.critic_names),
            "cmd_requested": [
                self.cmd_requested.linear_x,
                self.cmd_requested.linear_y,
                self.cmd_requested.angular_z,
            ],
            "cmd_filtered": [
                self.cmd_filtered.linear_x,
                self.cmd_filtered.linear_y,
                self.cmd_filtered.angular_z,
            ],
            "optimized_cost": self.optimized_cost,
            "feasible_candidate_count": int(np.sum(self.action_feasibility_mask)),
            "safety_override": self.safety_override,
            "safety_override_reason": self.safety_override_reason,
            "planning_time_ms": self.planning_time_ms,
            "planning_deadline_mode": self.planning_deadline_mode,
            "planning_deadline_exceeded": self.planning_deadline_exceeded,
            "action_valid_mask": self.action_valid_mask,
            "planning_status": self.planning_status,
            "candidate_weights_available": self.optimizer_executed,
            "optimizer_executed": self.optimizer_executed,
            "iteration_count": self.iteration_count,
            "iteration_index": self.iteration_index,
            "iteration_convention": self.iteration_convention,
            "input_max_sensor_available_time_ns": self.input_max_sensor_available_time_ns,
            "local_goal_available": self.local_goal_available,
            "local_goal_odom": [float(v) for v in self.local_goal],
            "local_costmap_meta": self.local_costmap.metadata_dict(),
        }


class MPPIBaselineController:
    """No-WM Mecanum MPPI baseline planner strictly obeying D17 and anti-GT rules."""

    def __init__(
        self,
        config: MPPIBaselineConfig,
        calibration: SensorCalibrationBundle,
    ) -> None:
        self._cfg = require_type(config, MPPIBaselineConfig, "config")
        self._calibration = require_type(
            calibration, SensorCalibrationBundle, "calibration"
        )
        self._drive = config.to_drive_profile()
        self._costmap_builder = LocalCostmapBuilder(config)
        self._rng = np.random.Generator(np.random.PCG64(0))
        self._episode_id: str = "uninitialized"
        self._plan_counter: int = 0
        self._ref_path: ReferencePathOdom | None = None
        self._nominal_controls: np.ndarray = np.zeros(
            (config.horizon_steps, 3), dtype=np.float64
        )
        self._last_cmd_filtered: Twist2D = Twist2D(0.0, 0.0, 0.0)
        self._last_plan_time_ns: int | None = None

    @property
    def config(self) -> MPPIBaselineConfig:
        return self._cfg

    @property
    def reference_path(self) -> ReferencePathOdom | None:
        return self._ref_path

    def reset(
        self,
        *,
        episode_id: str,
        mission_initial_pose_world: Pose2D | tuple[float, float, float],
        mission_goal_world_xy: tuple[float, float],
        seed: int,
        static_collision: WorldCollision | None = None,
        explicit_waypoints_world: list[tuple[float, float]] | None = None,
    ) -> ReferencePathOdom:
        """Reset sampler RNG, warm-start sequence, and static reference path cleanly."""
        integer(seed, "seed", minimum=0)
        self._episode_id = str(episode_id)
        self._plan_counter = 0
        self._rng = np.random.Generator(np.random.PCG64(int(seed)))
        self._nominal_controls = np.zeros(
            (self._cfg.horizon_steps, 3), dtype=np.float64
        )
        self._last_cmd_filtered = Twist2D(0.0, 0.0, 0.0)
        self._last_plan_time_ns = None
        self._ref_path = build_static_reference_path_odom(
            mission_initial_pose_world=mission_initial_pose_world,
            mission_goal_world_xy=mission_goal_world_xy,
            static_collision=static_collision,
            robot_clearance_radius_m=(
                self._cfg.robot_radius_m + self._cfg.static_clearance_margin_m
            ),
            waypoint_spacing_m=self._cfg.waypoint_spacing_m,
            explicit_waypoints_world=explicit_waypoints_world,
        )
        return self._ref_path

    @staticmethod
    def _max_input_available_time_ns(view: PolicyObservationView) -> int | None:
        times = [
            slot.sample.available_time_ns
            for slot in view.sensors
            if slot.status == "valid" and slot.sample is not None
        ]
        return max(times) if times else None

    def _fallback_result(
        self,
        *,
        plan_id: str,
        view: PolicyObservationView,
        costmap: LocalCostmap,
        local_path: np.ndarray,
        local_goal: np.ndarray,
        reason: str,
        status: PlanningStatus,
        t_start: float,
        local_goal_available: bool = False,
    ) -> MPPIPlanResult:
        cfg = self._cfg
        h = cfg.horizon_steps
        b = cfg.num_samples
        zero_u = np.zeros((h, 3), dtype=np.float64)
        odom_pose = (
            view.odom_pose_est if view.odom_pose_est is not None else (0.0, 0.0, 0.0)
        )
        zero_traj = rollout_mecanum_odom(odom_pose, zero_u, dt_s=cfg.model_dt_s)
        stop_req = Twist2D(0.0, 0.0, 0.0)
        stop_lim = self._drive.limit(stop_req, self._last_cmd_filtered, cfg.control_dt_s)
        # Ensure non-negative vx in robot_base.
        stop_lim = Twist2D(
            max(cfg.min_vx_mps, stop_lim.linear_x), stop_lim.linear_y, stop_lim.angular_z
        )
        self._last_cmd_filtered = stop_lim
        self._nominal_controls = zero_u.copy()
        self._last_plan_time_ns = view.query_time_ns
        elapsed_ms = (perf_counter() - t_start) * 1000.0
        # Never fabricate softmax weights or costs when the optimizer did not execute.
        return MPPIPlanResult(
            plan_id=plan_id,
            planning_timestamp_ns=view.query_time_ns,
            action_apply_timestamp_ns=view.query_time_ns,
            control_dt_s=cfg.control_dt_s,
            model_dt_s=cfg.model_dt_s,
            optimized_controls=zero_u,
            predicted_states=zero_traj,
            sampled_controls=np.zeros((b, h, 3), dtype=np.float64),
            sampled_trajectories=np.broadcast_to(
                zero_traj[None, :, :], (b, h + 1, 3)
            ).copy(),
            candidate_costs=np.full(b, np.nan, dtype=np.float64),
            cost_components=np.full((b, len(CRITIC_NAMES)), np.nan, dtype=np.float64),
            critic_names=CRITIC_NAMES,
            candidate_weights=np.zeros(b, dtype=np.float64),
            optimized_cost=None,
            selected_control_sequence=zero_u.copy(),
            action_feasibility_mask=np.zeros(b, dtype=bool),
            cmd_requested=stop_req,
            cmd_filtered=stop_lim,
            safety_override=True,
            safety_override_reason=reason,
            local_reference_path=local_path,
            local_costmap=costmap,
            local_goal=local_goal,
            planning_time_ms=elapsed_ms,
            planning_deadline_mode=cfg.planning_deadline_mode,
            planning_deadline_exceeded=elapsed_ms > cfg.max_planning_time_ms,
            action_valid_mask=True,
            planning_status=status,
            optimizer_executed=False,
            iteration_count=0,
            iteration_index=-1,
            iteration_convention="not_executed_fallback",
            iteration_traces=(),
            input_max_sensor_available_time_ns=self._max_input_available_time_ns(view),
            local_goal_available=local_goal_available,
            temperature=cfg.temperature,
        )

    def _sample_controls(
        self,
        nominal: np.ndarray,
        previous_twist: tuple[float, float, float],
    ) -> np.ndarray:
        cfg = self._cfg
        b = cfg.num_samples
        h = cfg.horizon_steps

        # Generate smooth Gaussian perturbations with deterministic PCG64 generator.
        raw_noise = self._rng.normal(0.0, 1.0, size=(b, h, 3))
        sigmas = np.array(
            [cfg.sigma_vx_mps, cfg.sigma_vy_mps, cfg.sigma_omega_radps], dtype=np.float64
        )
        raw_noise *= sigmas[None, None, :]
        alpha = cfg.smooth_alpha
        if 0.0 < alpha < 1.0:
            smooth = np.empty_like(raw_noise)
            smooth[:, 0, :] = raw_noise[:, 0, :]
            for step in range(1, h):
                smooth[:, step, :] = (
                    (1.0 - alpha) * smooth[:, step - 1, :] + alpha * raw_noise[:, step, :]
                )
            noise = smooth
        else:
            noise = raw_noise

        samples = nominal[None, :, :] + noise

        if cfg.include_structured_candidates and b >= STRUCTURED_AND_NOMINAL_SAMPLE_COUNT:
            # Structured baseline candidates guarantee safe stop, wait, and lateral passing
            # are always evaluated fairly without reverse or pocket search.
            samples[0, :, :] = 0.0  # Pure safe stop / wait
            samples[1, :, :] = [0.12, 0.0, 0.0]  # Gentle forward creep
            samples[2, :, :] = [0.35, 0.0, 0.0]  # Steady forward cruise
            samples[3, :, :] = [0.22, 0.28, 0.0]  # Forward + lateral left pass
            samples[4, :, :] = [0.22, -0.28, 0.0]  # Forward + lateral right pass
            samples[5, :, :] = [0.0, 0.26, 0.0]  # Pure lateral shift left (yield)
            samples[6, :, :] = [0.0, -0.26, 0.0]  # Pure lateral shift right (yield)
            samples[7, :, :] = nominal  # Unperturbed warm-start nominal

        return project_mecanum_controls(
            samples, previous_twist=previous_twist, dt_s=cfg.model_dt_s, config=cfg
        )

    def _evaluate_candidates(
        self,
        *,
        controls: np.ndarray,
        trajectories: np.ndarray,
        odom_pose: tuple[float, float, float],
        costmap: LocalCostmap,
        local_path: np.ndarray,
        local_goal: np.ndarray,
        remaining_dist_m: float,
        view: PolicyObservationView,
        risk_map_hook: RiskMapHook | None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Compute ``(total_costs [B], cost_components [B, C], feasible_mask [B])``."""
        cfg = self._cfg
        b, h_plus_1, _ = trajectories.shape
        h = h_plus_1 - 1
        future_xy = trajectories[:, 1:, :2]  # (B, H, 2) in odom
        future_yaw = trajectories[:, 1:, 2]  # (B, H) in odom
        terminal_xy = trajectories[:, -1, :2]

        # Critic 0: Goal progress (terminal + step distance to local_goal).
        term_dist = np.hypot(
            terminal_xy[:, 0] - local_goal[0], terminal_xy[:, 1] - local_goal[1]
        )
        step_dist = np.hypot(
            future_xy[:, :, 0] - local_goal[0], future_xy[:, :, 1] - local_goal[1]
        )
        c_goal = cfg.goal_progress_weight * (2.0 * term_dist + np.mean(step_dist, axis=1))

        # Critic 1: Path tracking (distance to nearest point on local_reference_path).
        # Broadcast (B, H, 1, 2) - (1, 1, L, 2) -> (B, H, L)
        diff_path = future_xy[:, :, None, :] - local_path[None, None, :, :2]
        min_path_d = np.min(np.hypot(diff_path[:, :, :, 0], diff_path[:, :, :, 1]), axis=2)
        c_path = cfg.path_tracking_weight * np.mean(min_path_d**2 + 0.5 * min_path_d, axis=1)

        # Critic 2: Heading alignment toward local_goal tangent.
        target_yaw = float(local_goal[2])
        yaw_err = 1.0 - np.cos(future_yaw - target_yaw)
        c_heading = cfg.heading_alignment_weight * np.mean(yaw_err, axis=1)

        # Critic 3: Observable local costmap (LiDAR + Depth + tracked human current footprint).
        flat_base = odom_to_robot_base_xy(future_xy.reshape(-1, 2), odom_pose).reshape(
            b, h, 2
        )
        cm_costs, cm_lethals = sample_costmap_points(costmap, flat_base)
        time_weights = np.linspace(1.3, 0.7, h, dtype=np.float64)[None, :]
        lethal_counts = np.sum(cm_lethals, axis=1)
        c_obs = (
            cfg.lethal_obstacle_penalty * lethal_counts
            + cfg.obstacle_cost_weight * np.mean(cm_costs * time_weights, axis=1)
        )

        # Critic 4: Dynamic tracked humans via constant-velocity forward prediction (ZERO GT!).
        c_human = np.zeros(b, dtype=np.float64)
        human_hard_hits = np.zeros(b, dtype=np.int64)
        if (
            cfg.use_tracked_humans
            and view.human_tracks.status == "valid"
            and view.human_tracks.frame_id == ROBOT_BASE_FRAME
        ):
            active = np.flatnonzero(view.human_tracks.valid_mask)
            if len(active) > 0:
                t_steps = (np.arange(1, h + 1, dtype=np.float64) * cfg.model_dt_s)[
                    None, :
                ]
                r_hard = (
                    cfg.robot_radius_m + cfg.human_radius_m + cfg.human_hard_clearance_m
                )
                r_soft = r_hard + cfg.human_soft_clearance_m
                for slot_idx in active:
                    row = view.human_tracks.tracks[slot_idx]
                    hx0, hy0, hvx, hvy = (
                        float(row[0]),
                        float(row[1]),
                        float(row[2]),
                        float(row[3]),
                    )
                    # Damp uncertain velocity smoothly over long prediction horizon.
                    hx_t = hx0 + hvx * np.minimum(t_steps, 1.5)
                    hy_t = hy0 + hvy * np.minimum(t_steps, 1.5)
                    d_bh = np.hypot(flat_base[:, :, 0] - hx_t, flat_base[:, :, 1] - hy_t)
                    # Slight uncertainty margin growth with horizon step.
                    hard_hit = d_bh < r_hard
                    human_hard_hits += np.sum(hard_hit, axis=1)
                    soft_pen = np.clip((r_soft - d_bh) / max(r_soft - r_hard, 1e-3), 0.0, 1.0)
                    c_human += (
                        cfg.human_lethal_penalty * np.sum(hard_hit, axis=1)
                        + cfg.dynamic_human_cost_weight
                        * np.mean((soft_pen**2) * time_weights, axis=1)
                    )

        # Critic 5: Control smoothness + mild lateral/yaw effort regularization.
        du = np.diff(controls, axis=1)
        c_smooth = (
            cfg.smoothness_weight * np.mean(np.sum(du**2, axis=2), axis=1)
            + cfg.lateral_effort_weight * np.mean(controls[:, :, 1] ** 2, axis=1)
            + 0.05 * np.mean(controls[:, :, 2] ** 2, axis=1)
        )

        # Critic 6: Gentle progress incentive when far from goal (never overrides safety).
        if remaining_dist_m > cfg.goal_tolerance_m:
            c_wait = cfg.wait_progress_weight * np.mean(
                np.maximum(0.0, 0.25 - controls[:, :, 0]), axis=1
            )
        else:
            c_wait = 2.0 * np.mean(
                controls[:, :, 0] ** 2 + controls[:, :, 1] ** 2, axis=1
            )

        components = np.column_stack(
            (c_goal, c_path, c_heading, c_obs, c_human, c_smooth, c_wait)
        )
        total_costs = np.sum(components, axis=1)
        if risk_map_hook is not None:
            risk_cost = np.asarray(risk_map_hook(trajectories, view), dtype=np.float64)
            if risk_cost.shape != (b,):
                raise ContractError(f"risk_map_hook must return shape ({b},)")
            total_costs = total_costs + risk_cost

        feasible_mask = (lethal_counts == 0) & (human_hard_hits == 0)
        return total_costs, components, feasible_mask

    def _apply_safety_shield(
        self,
        *,
        cmd_requested: Twist2D,
        selected_controls: np.ndarray,
        opt_feasible: bool,
        sampled_controls: np.ndarray,
        candidate_costs: np.ndarray,
        feasible_mask: np.ndarray,
        view: PolicyObservationView,
    ) -> tuple[Twist2D, np.ndarray, bool, str | None, PlanningStatus]:
        """Independent observable safety shield on top of MPPI optimizer output."""
        cfg = self._cfg
        override = False
        reason: str | None = None
        status: PlanningStatus = "success"
        cmd = cmd_requested
        seq = selected_controls.copy()

        # 1. Non-convex mean safety check: if weighted mean collides, pick best feasible candidate
        #    or issue safe stop if NO candidate in batch is feasible.
        if not opt_feasible:
            if np.any(feasible_mask):
                feas_idx = np.flatnonzero(feasible_mask)
                best_idx = int(feas_idx[int(np.argmin(candidate_costs[feas_idx]))])
                seq = sampled_controls[best_idx].copy()
                cmd = Twist2D(float(seq[0, 0]), float(seq[0, 1]), float(seq[0, 2]))
                override = True
                reason = "optimizer_mean_infeasible_selected_best_feasible"
            else:
                seq[:] = 0.0
                cmd = Twist2D(0.0, 0.0, 0.0)
                return cmd, seq, True, "infeasible_all_candidates_blocked", "infeasible"

        # 2. Immediate raw LiDAR swept-corridor proximity shield along commanded velocity vector.
        v_lin = hypot(cmd.linear_x, cmd.linear_y)
        if v_lin > 0.03:
            lidar_sample = (
                view.sample(LIDAR_SENSOR_ID)
                if any(s.sensor_id == LIDAR_SENSOR_ID for s in view.sensors)
                else None
            )
            if (
                lidar_sample is not None
                and lidar_sample.payload is not None
                and self._calibration.lidar_config is not None
            ):
                ranges = np.asarray(lidar_sample.payload.values, dtype=np.float64)
                valid = (
                    np.asarray(lidar_sample.payload.valid_mask, dtype=bool)
                    if lidar_sample.payload.valid_mask is not None
                    else None
                )
                pts_base, mask = lidar_scan_to_robot_base_xy(
                    ranges, valid, self._calibration
                )
                if np.any(mask):
                    pts_v = pts_base[mask]
                    ux = cmd.linear_x / v_lin
                    uy = cmd.linear_y / v_lin
                    proj_along = pts_v[:, 0] * ux + pts_v[:, 1] * uy
                    proj_perp = np.abs(-pts_v[:, 0] * uy + pts_v[:, 1] * ux)
                    stop_ahead = cfg.robot_radius_m + cfg.lidar_stop_clearance_m
                    corridor_half = cfg.robot_radius_m + 0.035
                    blocked = (
                        (proj_along > 0.0)
                        & (proj_along <= stop_ahead)
                        & (proj_perp <= corridor_half)
                    )
                    if np.any(blocked):
                        seq[:] = 0.0
                        cmd = Twist2D(0.0, 0.0, 0.0)
                        return cmd, seq, True, "lidar_proximity_shield", "infeasible"

        # 3. Immediate onboard tracked-human proximity shield (next human_stop_horizon_s).
        if (
            v_lin > 0.02
            and cfg.use_tracked_humans
            and view.human_tracks.status == "valid"
            and view.human_tracks.frame_id == ROBOT_BASE_FRAME
        ):
            active = np.flatnonzero(view.human_tracks.valid_mask)
            stop_h_thresh = (
                cfg.robot_radius_m + cfg.human_radius_m + cfg.human_stop_clearance_m
            )
            t_probes = (0.10, 0.20, cfg.human_stop_horizon_s)
            for slot_idx in active:
                row = view.human_tracks.tracks[slot_idx]
                hx0, hy0, hvx, hvy = (
                    float(row[0]),
                    float(row[1]),
                    float(row[2]),
                    float(row[3]),
                )
                for tp in t_probes:
                    rx_p = cmd.linear_x * tp
                    ry_p = cmd.linear_y * tp
                    hx_p = hx0 + hvx * tp
                    hy_p = hy0 + hvy * tp
                    if hypot(rx_p - hx_p, ry_p - hy_p) <= stop_h_thresh:
                        # Only block if motion decreases or maintains dangerously close distance.
                        curr_d = hypot(hx0, hy0)
                        next_d = hypot(rx_p - hx_p, ry_p - hy_p)
                        if next_d <= curr_d + 0.02 or curr_d <= stop_h_thresh:
                            seq[:] = 0.0
                            cmd = Twist2D(0.0, 0.0, 0.0)
                            return cmd, seq, True, "human_proximity_shield", "infeasible"

        return cmd, seq, override, reason, status

    def plan(
        self,
        view: PolicyObservationView,
        *,
        risk_map_hook: RiskMapHook | None = None,
    ) -> MPPIPlanResult:
        """Compute one causal, GT-free Mecanum MPPI plan from ``PolicyObservationView``."""
        t_start = perf_counter()
        assert_policy_view_clean(view)
        if self._ref_path is None:
            raise ContractError("call MPPIBaselineController.reset() before plan()")

        cfg = self._cfg
        self._plan_counter += 1
        plan_id = f"{self._episode_id}:plan:{self._plan_counter:06d}"

        # Build local costmap strictly from onboard view.
        costmap = self._costmap_builder.build(view, self._calibration)

        # Verify required onboard sensors are valid and causal.
        odom_ok = view.odom_pose_est is not None and (
            not cfg.require_odometry
            or (
                any(s.sensor_id == ODOMETRY_SENSOR_ID for s in view.sensors)
                and view.slot(ODOMETRY_SENSOR_ID).status == "valid"
            )
        )
        lidar_ok = not cfg.require_lidar or (
            any(s.sensor_id == LIDAR_SENSOR_ID for s in view.sensors)
            and view.slot(LIDAR_SENSOR_ID).status == "valid"
        )
        if not (odom_ok and lidar_ok):
            empty_path = np.zeros((cfg.local_num_points, 3), dtype=np.float64)
            empty_goal = np.zeros(3, dtype=np.float64)
            missing_parts = []
            if not odom_ok:
                missing_parts.append("odometry")
            if not lidar_ok:
                missing_parts.append("lidar")
            return self._fallback_result(
                plan_id=plan_id,
                view=view,
                costmap=costmap,
                local_path=empty_path,
                local_goal=empty_goal,
                reason=f"missing_required_sensors:{','.join(missing_parts)}",
                status="fallback",
                t_start=t_start,
            )

        odom_pose = view.odom_pose_est
        assert odom_pose is not None
        local_path, local_goal, remaining_dist = extract_local_reference(
            self._ref_path,
            odom_pose,
            num_points=cfg.local_num_points,
            lookahead_distance_m=cfg.lookahead_distance_m,
        )

        # Shift warm-start nominal control sequence cleanly when time advances.
        if (
            self._last_plan_time_ns is not None
            and view.query_time_ns > self._last_plan_time_ns
        ):
            elapsed_s = (view.query_time_ns - self._last_plan_time_ns) / 1e9
            shift = round(elapsed_s / cfg.model_dt_s)
            if 0 < shift < cfg.horizon_steps:
                self._nominal_controls[:-shift] = self._nominal_controls[shift:]
                self._nominal_controls[-shift:] = self._nominal_controls[-shift - 1]
            elif shift >= cfg.horizon_steps:
                self._nominal_controls[:] = 0.0

        prev_twist = (
            self._last_cmd_filtered.linear_x,
            self._last_cmd_filtered.linear_y,
            self._last_cmd_filtered.angular_z,
        )

        # Run MPPI sampling & weighted update iterations.
        u_opt = self._nominal_controls.copy()
        sampled_u = np.zeros((cfg.num_samples, cfg.horizon_steps, 3), dtype=np.float64)
        sampled_traj = np.zeros(
            (cfg.num_samples, cfg.horizon_steps + 1, 3), dtype=np.float64
        )
        costs = np.zeros(cfg.num_samples, dtype=np.float64)
        components = np.zeros((cfg.num_samples, len(CRITIC_NAMES)), dtype=np.float64)
        weights = np.full(cfg.num_samples, 1.0 / cfg.num_samples, dtype=np.float64)
        feasible_mask = np.zeros(cfg.num_samples, dtype=bool)
        iter_traces: list[MPPIIterationSnapshot] = []

        for iter_idx in range(cfg.num_iterations):
            sampled_u = self._sample_controls(u_opt, prev_twist)
            sampled_traj = rollout_mecanum_odom(
                odom_pose, sampled_u, dt_s=cfg.model_dt_s
            )
            costs, components, feasible_mask = self._evaluate_candidates(
                controls=sampled_u,
                trajectories=sampled_traj,
                odom_pose=odom_pose,
                costmap=costmap,
                local_path=local_path,
                local_goal=local_goal,
                remaining_dist_m=remaining_dist,
                view=view,
                risk_map_hook=risk_map_hook,
            )
            min_cost = float(np.min(costs))
            scaled = -(costs - min_cost) / cfg.temperature
            scaled = np.clip(scaled, -60.0, 0.0)
            exp_w = np.exp(scaled)
            w_sum = float(np.sum(exp_w))
            if not np.isfinite(w_sum) or w_sum <= 1e-12:
                return self._fallback_result(
                    plan_id=plan_id,
                    view=view,
                    costmap=costmap,
                    local_path=local_path,
                    local_goal=local_goal,
                    reason="non_finite_optimizer_weights",
                    status="error",
                    t_start=t_start,
                    local_goal_available=True,
                )
            weights = exp_w / w_sum
            u_raw = np.tensordot(weights, sampled_u, axes=([0], [0]))
            u_opt = project_mecanum_controls(
                u_raw, previous_twist=prev_twist, dt_s=cfg.model_dt_s, config=cfg
            )
            if cfg.num_iterations > 1:
                iter_traces.append(
                    MPPIIterationSnapshot(
                        iteration_index=iter_idx,
                        sampled_controls=sampled_u.copy(),
                        candidate_costs=costs.copy(),
                        cost_components=components.copy(),
                        candidate_weights=weights.copy(),
                        optimized_controls=u_opt.copy(),
                    )
                )

        # Roll out and evaluate final optimized control sequence.
        pred_states = rollout_mecanum_odom(odom_pose, u_opt, dt_s=cfg.model_dt_s)
        opt_costs, _, opt_feas_arr = self._evaluate_candidates(
            controls=u_opt[None, :, :],
            trajectories=pred_states[None, :, :],
            odom_pose=odom_pose,
            costmap=costmap,
            local_path=local_path,
            local_goal=local_goal,
            remaining_dist_m=remaining_dist,
            view=view,
            risk_map_hook=risk_map_hook,
        )
        opt_cost = float(opt_costs[0])
        opt_feasible = bool(opt_feas_arr[0])

        cmd_requested = Twist2D(
            float(u_opt[0, 0]), float(u_opt[0, 1]), float(u_opt[0, 2])
        )

        # Apply independent observable safety shield.
        goal_xy = self._ref_path.goal_xy
        dist_to_final_goal = hypot(goal_xy[0] - odom_pose[0], goal_xy[1] - odom_pose[1])
        if dist_to_final_goal <= 0.03:
            cmd_safe = Twist2D(0.0, 0.0, 0.0)
            selected_seq = np.zeros_like(u_opt)
            safety_override = False
            safety_reason = None
            status: PlanningStatus = "success"
        else:
            (
                cmd_safe,
                selected_seq,
                safety_override,
                safety_reason,
                status,
            ) = self._apply_safety_shield(
                cmd_requested=cmd_requested,
                selected_controls=u_opt,
                opt_feasible=opt_feasible,
                sampled_controls=sampled_u,
                candidate_costs=costs,
                feasible_mask=feasible_mask,
                view=view,
            )

        # Enforce exact DriveProfile actuator limit & non-negative vx over control_dt_s.
        cmd_filtered = self._drive.limit(
            cmd_safe, self._last_cmd_filtered, cfg.control_dt_s
        )
        cmd_filtered = Twist2D(
            max(cfg.min_vx_mps, cmd_filtered.linear_x),
            float(np.clip(cmd_filtered.linear_y, -cfg.max_vy_mps, cfg.max_vy_mps)),
            float(np.clip(cmd_filtered.angular_z, -cfg.max_omega_radps, cfg.max_omega_radps)),
        )

        # Wall-clock planning deadline. The overrun is always recorded; only the
        # enforce_wall_clock mode acts on it, because acting on host timing makes a seeded
        # simulation depend on CPU load (D20).
        elapsed_ms = (perf_counter() - t_start) * 1000.0
        deadline_exceeded = elapsed_ms > cfg.max_planning_time_ms
        if deadline_exceeded and cfg.planning_deadline_mode == "enforce_wall_clock":
            stop_lim = self._drive.limit(
                Twist2D(0.0, 0.0, 0.0), self._last_cmd_filtered, cfg.control_dt_s
            )
            cmd_filtered = Twist2D(
                max(cfg.min_vx_mps, stop_lim.linear_x),
                stop_lim.linear_y,
                stop_lim.angular_z,
            )
            selected_seq = np.zeros_like(u_opt)
            safety_override = True
            safety_reason = "planning_deadline_exceeded"
            status = "fallback"

        self._nominal_controls = selected_seq.copy()
        self._last_cmd_filtered = cmd_filtered
        self._last_plan_time_ns = view.query_time_ns

        return MPPIPlanResult(
            plan_id=plan_id,
            planning_timestamp_ns=view.query_time_ns,
            action_apply_timestamp_ns=view.query_time_ns,
            control_dt_s=cfg.control_dt_s,
            model_dt_s=cfg.model_dt_s,
            optimized_controls=u_opt,
            predicted_states=pred_states,
            sampled_controls=sampled_u,
            sampled_trajectories=sampled_traj,
            candidate_costs=costs,
            cost_components=components,
            critic_names=CRITIC_NAMES,
            candidate_weights=weights,
            optimized_cost=opt_cost,
            selected_control_sequence=selected_seq,
            action_feasibility_mask=feasible_mask,
            cmd_requested=cmd_requested,
            cmd_filtered=cmd_filtered,
            safety_override=safety_override,
            safety_override_reason=safety_reason,
            local_reference_path=local_path,
            local_costmap=costmap,
            local_goal=local_goal,
            planning_time_ms=elapsed_ms,
            planning_deadline_mode=cfg.planning_deadline_mode,
            planning_deadline_exceeded=deadline_exceeded,
            action_valid_mask=True,
            planning_status=status,
            optimizer_executed=True,
            iteration_count=cfg.num_iterations,
            iteration_index=cfg.num_iterations - 1,
            iteration_convention=(
                "all_iterations_with_final_primary"
                if len(iter_traces) > 1
                else "final_iteration_snapshot"
            ),
            iteration_traces=tuple(iter_traces),
            input_max_sensor_available_time_ns=self._max_input_available_time_ns(view),
            local_goal_available=True,
            temperature=cfg.temperature,
        )

    def recompute_costs(
        self,
        *,
        controls: np.ndarray,
        view: PolicyObservationView,
        costmap: LocalCostmap | None = None,
        local_path: np.ndarray | None = None,
        local_goal: np.ndarray | None = None,
        risk_map_hook: RiskMapHook | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Deterministic cost & rollout recomputation helper for TASK 09.08 QA verification."""
        assert_policy_view_clean(view)
        if self._ref_path is None:
            raise ContractError("controller must be reset before recompute_costs()")
        if view.odom_pose_est is None:
            raise ContractError("recompute_costs requires valid odometry in view")
        arr = np.asarray(controls, dtype=np.float64)
        single = arr.ndim == 2
        if single:
            arr = arr[None, :, :]
        cm = (
            self._costmap_builder.build(view, self._calibration)
            if costmap is None
            else costmap
        )
        lp, lg, rem = extract_local_reference(
            self._ref_path,
            view.odom_pose_est,
            num_points=self._cfg.local_num_points,
            lookahead_distance_m=self._cfg.lookahead_distance_m,
        )
        if local_path is not None:
            lp = np.asarray(local_path, dtype=np.float64)
        if local_goal is not None:
            lg = np.asarray(local_goal, dtype=np.float64)
        trajs = rollout_mecanum_odom(
            view.odom_pose_est, arr, dt_s=self._cfg.model_dt_s
        )
        tot, comps, feas = self._evaluate_candidates(
            controls=arr,
            trajectories=trajs,
            odom_pose=view.odom_pose_est,
            costmap=cm,
            local_path=lp,
            local_goal=lg,
            remaining_dist_m=rem,
            view=view,
            risk_map_hook=risk_map_hook,
        )
        if single:
            return tot[0], comps[0], feas[0], trajs[0]
        return tot, comps, feas, trajs
