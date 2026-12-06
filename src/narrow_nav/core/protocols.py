"""Typed ports and results shared by future adapters, controllers and orchestration."""

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Literal, Protocol, TypeVar

from .actions import HumanMotionRequest, HumanMotionResult, MotionBatch, RobotAction
from .errors import ContractError
from .metadata import EpisodeMetadata
from .observations import Observation, SensorObservation
from .planar_world import PlanarWorld
from .states import (
    CleanDepthFrame,
    CleanImuSample,
    CleanLidarScan,
    CleanOdometryReference,
    CleanWheelEncoderSample,
    GroundTruthState,
    HumanContext,
)
from .types import ROBOT_BASE_FRAME, WORLD_FRAME, Point2D
from .validation import (
    finite,
    frame_is,
    identifier,
    integer,
    require_type,
    uint64,
    unique,
)

SceneT_contra = TypeVar("SceneT_contra", contravariant=True)
PolicyConfigT_contra = TypeVar("PolicyConfigT_contra", contravariant=True)
BackendConfigT_contra = TypeVar("BackendConfigT_contra", contravariant=True)
ContactKind = Literal["robot_wall", "robot_human", "human_wall", "human_human"]


@dataclass(frozen=True, slots=True)
class ContactEvent:
    time_ns: int
    first_id: str
    second_id: str
    kind: ContactKind | None = None

    def __post_init__(self) -> None:
        integer(self.time_ns, "contact time_ns", minimum=1)
        identifier(self.first_id, "first_id")
        identifier(self.second_id, "second_id")
        if self.first_id >= self.second_id:
            raise ContractError("contact IDs must be distinct and sorted")
        if self.kind not in (
            None,
            "robot_wall",
            "robot_human",
            "human_wall",
            "human_human",
        ):
            raise ContractError("unknown contact kind")


@dataclass(frozen=True, slots=True)
class Clearance:
    """Signed planar footprint separation in metres at a snapshot."""

    robot_wall_m: float
    robot_human_m: float | None
    human_wall_m: float | None = None
    human_human_m: float | None = None

    def __post_init__(self) -> None:
        finite(self.robot_wall_m, "robot_wall_m")
        for name in ("robot_human_m", "human_wall_m", "human_human_m"):
            value = getattr(self, name)
            if value is not None:
                finite(value, name)


@dataclass(frozen=True, slots=True)
class AdapterSnapshot:
    ground_truth: GroundTruthState
    sensor_samples: tuple[SensorObservation, ...] = ()
    frame_ids: tuple[str, ...] = (WORLD_FRAME, ROBOT_BASE_FRAME)
    clean_depth: tuple[CleanDepthFrame, ...] = ()
    clean_lidar: tuple[CleanLidarScan, ...] = ()
    clean_imu: tuple[CleanImuSample, ...] = ()
    clean_wheel_encoder: tuple[CleanWheelEncoderSample, ...] = ()
    clean_odometry: tuple[CleanOdometryReference, ...] = ()
    capture_ground_truth: tuple[GroundTruthState, ...] = ()

    def __post_init__(self) -> None:
        require_type(self.ground_truth, GroundTruthState, "ground_truth")
        require_type(self.frame_ids, tuple, "frame_ids")
        frames = tuple(identifier(frame, "frame_id") for frame in self.frame_ids)
        unique(frames, "frame_ids")
        if not {WORLD_FRAME, ROBOT_BASE_FRAME}.issubset(frames):
            raise ContractError("frame_ids must include world and robot_base")
        require_type(self.sensor_samples, tuple, "sensor_samples")
        snap_time_ns = self.ground_truth.stamp.timestamp.time_ns
        for sample in self.sensor_samples:
            require_type(sample, SensorObservation, "sensor_sample")
            if sample.frame_id not in frames:
                raise ContractError(f"unregistered sensor frame {sample.frame_id!r}")
            if sample.capture_time_ns > snap_time_ns:
                raise ContractError(
                    "sensor sample cannot be captured after the snapshot"
                )
        unique(
            ((sample.sensor_id, sample.sample_index) for sample in self.sensor_samples),
            "samples",
        )
        require_type(self.capture_ground_truth, tuple, "capture_ground_truth")
        capture_times = {sample.capture_time_ns for sample in self.sensor_samples}
        for truth in self.capture_ground_truth:
            require_type(truth, GroundTruthState, "capture ground truth")
            if (
                truth.stamp.episode_id != self.ground_truth.stamp.episode_id
                or truth.stamp.timestamp.time_ns not in capture_times
            ):
                raise ContractError("capture ground truth must match a sample in this episode")
        unique(
            (truth.stamp.timestamp.time_ns for truth in self.capture_ground_truth),
            "capture ground truth times",
        )
        for label, items, item_type in (
            ("clean depth", self.clean_depth, CleanDepthFrame),
            ("clean lidar", self.clean_lidar, CleanLidarScan),
            ("clean imu", self.clean_imu, CleanImuSample),
            ("clean wheel encoder", self.clean_wheel_encoder, CleanWheelEncoderSample),
            ("clean odometry", self.clean_odometry, CleanOdometryReference),
        ):
            require_type(items, tuple, label)
            for item in items:
                require_type(item, item_type, label)
                if item.frame_id not in frames or item.capture_time_ns > snap_time_ns:
                    raise ContractError(
                        f"{label} must use a registered frame and capture time"
                    )
            unique((item.sample_index for item in items), label)


def _blocked_by_actor(
    value: object, aggregate: int, field: str
) -> tuple[tuple[str, int], ...]:
    """Per-human guard counts: unique human IDs with counts within the aggregate.

    The aggregate counts substeps in which any human was held back, so every per-human
    count is at most the aggregate and the aggregate is at most their sum.
    """
    require_type(value, tuple, field)
    seen: set[str] = set()
    counts = []
    for item in value:
        require_type(item, tuple, field)
        if len(item) != 2:
            raise ContractError(f"{field} entries must be (human_id, count)")
        human_id = identifier(item[0], f"{field} human ID")
        if human_id in seen:
            raise ContractError(f"{field} repeats {human_id}")
        seen.add(human_id)
        counts.append(integer(item[1], f"{field} count"))
    # Empty means a caller from before the per-human channel: only the aggregate is known.
    if counts and not (max(counts) <= aggregate <= sum(counts)):
        raise ContractError(f"{field} is inconsistent with the aggregate blocked count")
    return value


@dataclass(frozen=True, slots=True)
class AdapterStepResult:
    snapshot: AdapterSnapshot
    robot_delta_yaw: float
    contacts: tuple[ContactEvent, ...] = ()
    human_motion_blocked_substeps: int = 0
    # D13-PROD: substeps in this tick in which each human was held back, ((id, count), ...).
    human_motion_blocked_substeps_by_actor: tuple[tuple[str, int], ...] = ()

    def __post_init__(self) -> None:
        require_type(self.snapshot, AdapterSnapshot, "snapshot")
        finite(self.robot_delta_yaw, "robot_delta_yaw")
        integer(self.human_motion_blocked_substeps, "human_motion_blocked_substeps")
        _blocked_by_actor(
            self.human_motion_blocked_substeps_by_actor,
            self.human_motion_blocked_substeps,
            "human_motion_blocked_substeps_by_actor",
        )
        require_type(self.contacts, tuple, "contacts")
        for contact in self.contacts:
            require_type(contact, ContactEvent, "contact")


@dataclass(frozen=True, slots=True)
class SimulationStepResult:
    requested: MotionBatch
    limited: MotionBatch
    executed: MotionBatch
    observation: Observation
    ground_truth: GroundTruthState
    sensor_samples: tuple[SensorObservation, ...] = ()
    contacts: tuple[ContactEvent, ...] = ()
    terminated: bool = False
    truncated: bool = False
    end_reason: str | None = None
    clearance: Clearance | None = None
    human_motion_blocked_substeps: int = 0
    human_motion_blocked_substeps_by_actor: tuple[tuple[str, int], ...] = ()

    def __post_init__(self) -> None:
        require_type(self.requested, MotionBatch, "requested")
        for batch in (self.limited, self.executed):
            require_type(batch, MotionBatch, "motion batch")
            if (
                batch.stamp != self.requested.stamp
                or batch.entity_ids != self.requested.entity_ids
            ):
                raise ContractError("motion stages must share metadata and entity IDs")

        require_type(self.observation, Observation, "observation")
        require_type(self.ground_truth, GroundTruthState, "ground_truth")
        if self.clearance is not None:
            require_type(self.clearance, Clearance, "clearance")
        integer(self.human_motion_blocked_substeps, "human_motion_blocked_substeps")
        _blocked_by_actor(
            self.human_motion_blocked_substeps_by_actor,
            self.human_motion_blocked_substeps,
            "human_motion_blocked_substeps_by_actor",
        )
        start_stamp, end_stamp = self.requested.stamp, self.ground_truth.stamp
        if (
            self.observation.stamp != end_stamp
            or start_stamp.episode_id != end_stamp.episode_id
            or start_stamp.episode_seed != end_stamp.episode_seed
        ):
            raise ContractError(
                "step records must share episode identity and end snapshot metadata"
            )
        start, end = start_stamp.timestamp, end_stamp.timestamp
        dt_ns = end.time_ns - start.time_ns
        if (
            end.tick != start.tick + 1
            or dt_ns <= 0
            or start.time_ns != start.tick * dt_ns
        ):
            raise ContractError(
                "step must advance exactly one control tick at the same cadence"
            )
        if self.requested.entity_ids != self.ground_truth.entity_ids:
            raise ContractError(
                "motion stages and ground truth must describe the same entities"
            )

        require_type(self.sensor_samples, tuple, "sensor_samples")
        for sample in self.sensor_samples:
            require_type(sample, SensorObservation, "sensor_sample")
            if not start.time_ns < sample.available_time_ns <= end.time_ns:
                raise ContractError(
                    "published sensor sample must become available in this step"
                )
        unique(
            ((sample.sensor_id, sample.sample_index) for sample in self.sensor_samples),
            "samples",
        )

        require_type(self.contacts, tuple, "contacts")
        for contact in self.contacts:
            require_type(contact, ContactEvent, "contact")
            if not start.time_ns < contact.time_ns <= end.time_ns:
                raise ContractError("contact must occur in this step")

        require_type(self.terminated, bool, "terminated")
        require_type(self.truncated, bool, "truncated")
        if self.terminated and self.truncated:
            raise ContractError("step cannot be both terminated and truncated")
        if self.terminated or self.truncated:
            identifier(self.end_reason, "end_reason")
        elif self.end_reason is not None:
            raise ContractError("a running step cannot have an end_reason")

    @property
    def human_motion_results(self) -> tuple[HumanMotionResult, ...]:
        return tuple(
            HumanMotionResult(requested, limited, executed)
            for requested, limited, executed in zip(
                self.requested.humans,
                self.limited.humans,
                self.executed.humans,
                strict=True,
            )
        )


@dataclass(frozen=True, slots=True)
class SensorSeed:
    sensor_id: str
    seed: int

    def __post_init__(self) -> None:
        identifier(self.sensor_id, "sensor_id")
        uint64(self.seed, "seed")


@dataclass(frozen=True, slots=True)
class RobotMission:
    entity_id: str
    goal: Point2D

    def __post_init__(self) -> None:
        identifier(self.entity_id, "entity_id")
        frame_is(require_type(self.goal, Point2D, "goal").frame_id, WORLD_FRAME, "goal")


class SimulatorAdapter(Protocol[SceneT_contra]):
    def reset(
        self,
        scene: SceneT_contra,
        metadata: EpisodeMetadata,
        engine_seed: int,
        sensor_seeds: tuple[SensorSeed, ...],
    ) -> AdapterSnapshot: ...

    def advance(self, limited: MotionBatch) -> AdapterStepResult: ...


class RobotPolicy(Protocol[PolicyConfigT_contra]):
    def reset(
        self, mission: RobotMission, config: PolicyConfigT_contra, seed: int
    ) -> None: ...

    def propose(self, observation: Observation) -> RobotAction: ...


class HumanControllerBackend(Protocol[BackendConfigT_contra]):
    """One controller per episode, reset with its own seed and sorted roster."""

    def reset(
        self, config: BackendConfigT_contra, seed: int, entity_ids: tuple[str, ...]
    ) -> None: ...

    def propose(self, context: HumanContext) -> tuple[HumanMotionRequest, ...]: ...


@dataclass(frozen=True, slots=True)
class HumanBackendConfig:
    parameters: Mapping[str, object]
    control_dt_ns: int
    goal_tolerance_m: float
    max_acceleration_mps2: float
    max_speed_mps: float | None = None
    planar_world: PlanarWorld | None = None


class RegisteredHumanBackend(HumanControllerBackend[HumanBackendConfig], Protocol):
    @property
    def backend_id(self) -> str: ...

    @property
    def backend_version(self) -> str: ...
