"""Strict robot-policy observation reader and access-boundary enforcement.

Exposes ONLY causal onboard sensor streams, mission-derived observable navigation
context (``pointgoal_gps_compass``, ``heading`` from ``obs_odometry``), optional
onboard sensor-only human tracks, optional static map metadata (without dynamic
humans), and past actions. Blocks all ground-truth poses, out-of-FOV humans,
clean sensor references, H1-H3 labels, and future timestamps.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

from narrow_nav.core.errors import ContractError
from narrow_nav.core.observations import SensorObservation, SensorSlot
from narrow_nav.core.states import (
    CleanDepthFrame,
    CleanImuSample,
    CleanLidarScan,
    CleanOdometryReference,
    CleanWheelEncoderSample,
    GroundTruthState,
    HumanContext,
)
from narrow_nav.core.types import Pose2D
from narrow_nav.core.validation import identifier, integer, require_type
from narrow_nav.simulation.proprioception_config import ODOMETRY_SENSOR_ID

from .calibration import (
    SensorCalibrationBundle,
    compute_pointgoal_and_heading,
    world_goal_to_odom_goal,
)
from .synchronizer import ActionSubtick, CausalSensorSynchronizer, SynchronizedFrame
from .tracker import (
    HumanTracksOutput,
    SensorHumanTracker,
    disabled_human_tracks_output,
)

FORBIDDEN_POLICY_VIEW_KEYS: frozenset[str] = frozenset(
    {
        "ground_truth",
        "gt_robot_pose_world",
        "gt_robot_vel_body_inst",
        "gt_robot_vel_world_inst",
        "gt_human_state",
        "gt_human_trajectories",
        "gt_bev_occupancy",
        "qa_bev_layers",
        "action_feasibility_mask_gt",
        "gt_interaction_events",
        "reaction_class_gt",
        "behavior_profile",
        "human_model_policy",
        "human_desired_motion",
        "desired_velocity_world",
        "sensor_clean_reference",
        "clean_depth",
        "clean_lidar",
        "clean_imu",
        "clean_wheel_encoder",
        "clean_odometry",
        "human_valid_mask",
        "human_visibility_mask",
        "sensor_visibility",
        "capture_ground_truth",
        "actor_profiles",
        "human_actor_ids",
        "executed_velocity_world",
        "privileged_gt_proxy",
    }
)

_FORBIDDEN_RUNTIME_TYPES = (
    GroundTruthState,
    HumanContext,
    CleanDepthFrame,
    CleanLidarScan,
    CleanImuSample,
    CleanWheelEncoderSample,
    CleanOdometryReference,
)


def assert_policy_view_clean(
    payload: Any,
    *,
    query_time_ns: int | None = None,
    _path: str = "root",
) -> None:
    """Recursively verify that a policy input contains zero GT/clean/future leaks."""
    if isinstance(payload, _FORBIDDEN_RUNTIME_TYPES):
        raise ContractError(
            f"policy view leaked forbidden privileged object {type(payload).__name__} at {_path}"
        )
    if isinstance(payload, PolicyObservationView):
        if query_time_ns is not None and payload.query_time_ns > query_time_ns:
            raise ContractError("policy view timestamp exceeds query_time_ns")
        t_limit = payload.query_time_ns if query_time_ns is None else query_time_ns
        for slot in payload.sensors:
            if slot.sensor_id in FORBIDDEN_POLICY_VIEW_KEYS:
                raise ContractError(
                    f"policy view leaked forbidden sensor slot {slot.sensor_id!r}"
                )
            if slot.sample is not None and slot.sample.available_time_ns > t_limit:
                raise ContractError(
                    f"policy view leaked future sample for {slot.sensor_id!r}: "
                    f"{slot.sample.available_time_ns} > {t_limit}"
                )
        for act in payload.past_actions:
            if act.start_time_ns > t_limit:
                raise ContractError(
                    f"policy view leaked future action starting at {act.start_time_ns} > {t_limit}"
                )
        if payload.human_tracks.channel != "observation_only":
            raise ContractError(
                f"policy view human_tracks must have channel='observation_only', "
                f"got {payload.human_tracks.channel!r}"
            )
        if payload.static_map is not None:
            assert_policy_view_clean(
                payload.static_map, query_time_ns=t_limit, _path=f"{_path}.static_map"
            )
        return
    if isinstance(payload, SensorObservation):
        if payload.sensor_id in FORBIDDEN_POLICY_VIEW_KEYS:
            raise ContractError(
                f"policy view leaked forbidden sensor_id {payload.sensor_id!r} at {_path}"
            )
        if query_time_ns is not None and payload.available_time_ns > query_time_ns:
            raise ContractError(
                f"policy view leaked future SensorObservation at {_path}: "
                f"{payload.available_time_ns} > {query_time_ns}"
            )
        return
    if isinstance(payload, dict):
        for key, value in payload.items():
            if str(key) in FORBIDDEN_POLICY_VIEW_KEYS:
                raise ContractError(
                    f"policy view leaked forbidden key {key!r} at {_path}"
                )
            assert_policy_view_clean(
                value, query_time_ns=query_time_ns, _path=f"{_path}.{key}"
            )
    elif isinstance(payload, (list, tuple)):
        for idx, item in enumerate(payload):
            assert_policy_view_clean(
                item, query_time_ns=query_time_ns, _path=f"{_path}[{idx}]"
            )


@dataclass(frozen=True, slots=True)
class PolicyObservationView:
    """Immutable robot-visible observation bundle exposed to planning/control policies."""

    schema_version: int
    episode_id: str
    tick: int
    query_time_ns: int
    sensors: tuple[SensorSlot, ...]
    pointgoal_gps_compass: tuple[float, float] | None
    pointgoal_status: str
    heading_rad: float | None
    heading_status: str
    odom_pose_est: tuple[float, float, float] | None
    odom_twist_est_base: tuple[float, float, float] | None
    human_tracks: HumanTracksOutput
    static_map: dict[str, Any] | None = None
    past_actions: tuple[ActionSubtick, ...] = ()
    channel: str = "policy_observation_only"

    def __post_init__(self) -> None:
        if integer(self.schema_version, "schema_version") != 1:
            raise ContractError("PolicyObservationView requires schema_version=1")
        identifier(self.episode_id, "episode_id")
        integer(self.tick, "tick", minimum=0)
        integer(self.query_time_ns, "query_time_ns", minimum=0)
        assert_policy_view_clean(self, query_time_ns=self.query_time_ns)

    def slot(self, sensor_id: str) -> SensorSlot:
        for slot in self.sensors:
            if slot.sensor_id == sensor_id:
                return slot
        raise KeyError(f"sensor_id {sensor_id!r} not present in PolicyObservationView")

    def sample(self, sensor_id: str) -> SensorObservation | None:
        slot = self.slot(sensor_id)
        return slot.sample if slot.status == "valid" else None

    def to_metadata_dict(self) -> dict[str, Any]:
        """Serialize policy-safe metadata (passes ``assert_policy_view_clean``)."""
        data = {
            "schema_version": self.schema_version,
            "episode_id": self.episode_id,
            "tick": self.tick,
            "query_time_ns": self.query_time_ns,
            "channel": self.channel,
            "pointgoal_gps_compass": (
                list(self.pointgoal_gps_compass)
                if self.pointgoal_gps_compass is not None
                else None
            ),
            "pointgoal_status": self.pointgoal_status,
            "heading_rad": self.heading_rad,
            "heading_status": self.heading_status,
            "odom_pose_est": (
                list(self.odom_pose_est) if self.odom_pose_est is not None else None
            ),
            "odom_twist_est_base": (
                list(self.odom_twist_est_base)
                if self.odom_twist_est_base is not None
                else None
            ),
            "sensors": {
                slot.sensor_id: {
                    "status": slot.status,
                    "reason": slot.reason,
                    "sample_index": (
                        slot.sample.sample_index if slot.sample is not None else None
                    ),
                    "capture_time_ns": (
                        slot.sample.capture_time_ns if slot.sample is not None else None
                    ),
                    "available_time_ns": (
                        slot.sample.available_time_ns
                        if slot.sample is not None
                        else None
                    ),
                }
                for slot in self.sensors
            },
            "human_tracks": self.human_tracks.to_summary_dict(),
            "past_action_count": len(self.past_actions),
            "static_map_enabled": self.static_map is not None,
        }
        assert_policy_view_clean(data, query_time_ns=self.query_time_ns)
        return data


class PolicyObservationReader:
    """Builds causal, GT-free ``PolicyObservationView`` snapshots for robot policies.

    Mission goal coordinates are transformed ONCE at episode reset into the robot's
    initial ``odom`` frame using the declared mission start pose. Subsequent ticks
    depend ONLY on onboard causal sensor observations (never on ``GroundTruthState``).
    """

    def __init__(
        self,
        *,
        episode_id: str,
        mission_initial_pose_world: Pose2D | tuple[float, float, float],
        mission_goal_world_xy: tuple[float, float],
        synchronizer: CausalSensorSynchronizer,
        calibration: SensorCalibrationBundle,
        tracker: SensorHumanTracker | None = None,
        enable_pointgoal: bool = True,
        enable_heading: bool = True,
        static_map: dict[str, Any] | None = None,
        n_max_tracks: int = 6,
    ) -> None:
        identifier(episode_id, "episode_id")
        require_type(synchronizer, CausalSensorSynchronizer, "synchronizer")
        require_type(calibration, SensorCalibrationBundle, "calibration")
        if static_map is not None:
            assert_policy_view_clean(static_map)
        self._episode_id = episode_id
        self._goal_odom_xy = world_goal_to_odom_goal(
            mission_initial_pose_world, mission_goal_world_xy
        )
        self._synchronizer = synchronizer
        self._calibration = calibration
        self._tracker = tracker
        self._enable_pointgoal = bool(enable_pointgoal)
        self._enable_heading = bool(enable_heading)
        self._static_map = dict(static_map) if static_map is not None else None
        self._n_max_tracks = int(n_max_tracks)

    @property
    def goal_odom_xy(self) -> tuple[float, float]:
        return self._goal_odom_xy

    def reset_mission(
        self,
        *,
        episode_id: str,
        mission_initial_pose_world: Pose2D | tuple[float, float, float],
        mission_goal_world_xy: tuple[float, float],
    ) -> None:
        """Reset episode mission anchor, synchronizer queues, and tracker state cleanly."""
        identifier(episode_id, "episode_id")
        self._episode_id = episode_id
        self._goal_odom_xy = world_goal_to_odom_goal(
            mission_initial_pose_world, mission_goal_world_xy
        )
        self._synchronizer.reset()
        if self._tracker is not None:
            self._tracker.reset()

    def build_view(
        self,
        query_time_ns: int,
        *,
        tick: int,
        past_actions: Sequence[ActionSubtick] = (),
        frame: SynchronizedFrame | None = None,
    ) -> PolicyObservationView:
        """Construct one strictly causal ``PolicyObservationView`` at ``query_time_ns``."""
        sync = (
            self._synchronizer.query(query_time_ns)
            if frame is None
            else require_type(frame, SynchronizedFrame, "frame")
        )
        if sync.query_time_ns != query_time_ns:
            raise ContractError("SynchronizedFrame query_time_ns mismatch")

        odom_sample = (
            sync.sample(ODOMETRY_SENSOR_ID)
            if any(s.sensor_id == ODOMETRY_SENSOR_ID for s in sync.slots)
            else None
        )

        pointgoal: tuple[float, float] | None = None
        pointgoal_status = "disabled_in_profile"
        heading: float | None = None
        heading_status = "disabled_in_profile"
        odom_pose_est: tuple[float, float, float] | None = None
        odom_twist_est: tuple[float, float, float] | None = None

        if odom_sample is not None:
            ctx = compute_pointgoal_and_heading(odom_sample, self._goal_odom_xy)
            odom_pose_est = ctx["odom_pose_est"]
            odom_twist_est = ctx["odom_twist_est_base"]
            if self._enable_pointgoal:
                pointgoal = ctx["pointgoal_gps_compass"]
                pointgoal_status = "valid"
            if self._enable_heading:
                heading = ctx["heading_rad"]
                heading_status = "valid"
        else:
            if self._enable_pointgoal:
                pointgoal_status = "missing_odometry"
            if self._enable_heading:
                heading_status = "missing_odometry"

        if self._tracker is not None:
            tracks = self._tracker.update(sync)
        else:
            tracks = disabled_human_tracks_output(
                query_time_ns, n_max=self._n_max_tracks
            )

        past_tuple = tuple(past_actions)
        for act in past_tuple:
            require_type(act, ActionSubtick, "past_action")
            if act.start_time_ns > query_time_ns:
                raise ContractError(
                    f"future action [{act.start_time_ns}, {act.end_time_ns}] "
                    f"forbidden in PolicyObservationView at {query_time_ns}"
                )

        return PolicyObservationView(
            schema_version=1,
            episode_id=self._episode_id,
            tick=tick,
            query_time_ns=query_time_ns,
            sensors=sync.slots,
            pointgoal_gps_compass=pointgoal,
            pointgoal_status=pointgoal_status,
            heading_rad=heading,
            heading_status=heading_status,
            odom_pose_est=odom_pose_est,
            odom_twist_est_base=odom_twist_est,
            human_tracks=tracks,
            static_map=self._static_map,
            past_actions=past_tuple,
        )
