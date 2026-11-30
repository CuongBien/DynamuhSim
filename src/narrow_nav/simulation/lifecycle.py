"""Engine-independent orchestration of one loaded world and its episodes."""

from dataclasses import dataclass, replace
from hashlib import sha256
from importlib.metadata import version
from itertools import pairwise
from math import atan2, cos, hypot, radians, sin
from pathlib import Path
from platform import python_version
from subprocess import CalledProcessError, check_output
from traceback import format_exception
from typing import Protocol
from uuid import uuid4

from omegaconf import DictConfig, ListConfig, OmegaConf

from narrow_nav.core.actions import (
    HumanMotion,
    MotionBatch,
    RobotAction,
    validate_human_requests,
)
from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.geometry import body_velocity_to_world
from narrow_nav.core.metadata import EpisodeConfig, EpisodeMetadata
from narrow_nav.core.observations import Observation, SensorObservation, SensorSlot
from narrow_nav.core.protocols import (
    AdapterSnapshot,
    AdapterStepResult,
    HumanBackendConfig,
    RegisteredHumanBackend,
    SensorSeed,
    SimulationStepResult,
    SimulatorAdapter,
)
from narrow_nav.core.seed import derive_seed
from narrow_nav.core.states import (
    CleanDepthFrame,
    CleanImuSample,
    CleanLidarScan,
    CleanOdometryReference,
    CleanWheelEncoderSample,
    GroundTruthState,
    HumanContext,
    Obstacle,
)
from narrow_nav.core.types import NS_PER_SECOND, Twist2D, Velocity2D
from narrow_nav.core.validation import positive, require_type, uint64, unique

from .backend import (
    DepthStreamMetadata,
    ImuStreamMetadata,
    LidarStreamMetadata,
    OdometryStreamMetadata,
    SimulationError,
    SimulationMetadata,
    WheelEncoderStreamMetadata,
)
from .collision_monitor import Clearance, measure_clearance
from .configuration import (
    drive_from_config,
    mecanum_sensor_heights,
    timing_from_config,
)
from .depth_config import (
    DEPTH_FRAME_ID,
    DEPTH_MODEL_VERSION,
    DEPTH_OPTICAL_OFFSET_XY_M,
    DEPTH_SENSOR_ID,
    depth_optical_rotation,
)
from .human_motion import HumanMotionLimits
from .lidar_config import LIDAR_FRAME_ID, LIDAR_MODEL_VERSION, LIDAR_SENSOR_ID
from .proprioception_config import (
    IMU_FRAME_ID,
    IMU_MODEL_VERSION,
    IMU_SENSOR_ID,
    ODOMETRY_FRAME_ID,
    ODOMETRY_MODEL_VERSION,
    ODOMETRY_PAYLOAD_SIZE,
    ODOMETRY_SENSOR_ID,
    WHEEL_ENCODER_FRAME_ID,
    WHEEL_ENCODER_MODEL_VERSION,
    WHEEL_ENCODER_SENSOR_ID,
)
from .robot_controller import DriveProfile
from .state_extractor import executed_motion
from .timing import Timing
from .world_builder import MJCF_ROOT, BuiltWorld, build_world
from .world_geometry import GEOMETRY_TOLERANCE_M, WorldCollision

_UNAVAILABLE_SENSORS = ("depth", "imu", "lidar", "odometry")
_KNOWN_SENSORS = ("depth", "imu", "lidar", "odometry", "wheel_encoder")
_STOP = Twist2D(0, 0, 0)
_HUMAN_STOP = Velocity2D(0, 0)
_DEADLOCK_PROBE_ANGLES_RAD: tuple[float, ...] = tuple(
    radians(deg) for deg in (0.0, 25.0, -25.0, 50.0, -50.0, 75.0, -75.0)
)


class RuntimeAdapter(SimulatorAdapter[BuiltWorld], Protocol):
    @property
    def version(self) -> str: ...

    def load(self, world: BuiltWorld, drive: DriveProfile) -> WorldCollision: ...

    def close(self) -> None: ...


@dataclass(frozen=True, slots=True)
class _Loaded:
    config: DictConfig
    episode: EpisodeConfig
    world: BuiltWorld
    timing: Timing
    drive: DriveProfile
    collision: WorldCollision
    sensor_slots: tuple[SensorSlot, ...]
    goal_tolerance_m: float
    human_limits: HumanMotionLimits
    human_obstacles: tuple[Obstacle, ...]
    goal_strict_inequality: bool = False
    terminate_on_deadlock: bool = False
    deadlock_progress_window_ns: int = 3_000_000_000
    deadlock_progress_eps_m: float = 0.05
    deadlock_escalation_ns: int = 5_000_000_000
    human_moving_speed_mps: float = 0.05
    conflict_ttc_horizon_s: float = 8.0
    path_conflict_margin_m: float = 0.60
    immediate_block_clearance_m: float = 0.60


def _git_provenance(repo: Path) -> tuple[str, bool]:
    try:
        commit = check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip()
        dirty = bool(
            check_output(
                ["git", "--no-optional-locks", "status", "--porcelain"],
                cwd=repo,
                text=True,
            )
        )
    except (OSError, CalledProcessError) as exc:
        raise SimulationError(
            "episode provenance requires a Git checkout with a commit"
        ) from exc
    return commit, dirty


class SimulationLifecycle:
    """Typed episode facade, with native operations delegated to the adapter."""

    def __init__(
        self,
        adapter: RuntimeAdapter,
        *,
        mjcf_root: Path = MJCF_ROOT,
        human_backend: RegisteredHumanBackend | None = None,
    ) -> None:
        self._adapter = adapter
        self._human_backend = human_backend
        self._mjcf_root = mjcf_root.resolve()
        self._run_id = uuid4().hex
        self._ordinal = 0
        self._closed = False
        self._loaded: _Loaded | None = None
        self._metadata: SimulationMetadata | None = None
        self._truth: GroundTruthState | None = None
        self._observation: Observation | None = None
        self._captured_depth: tuple[SensorObservation, ...] = ()
        self._clean_depth: tuple[CleanDepthFrame, ...] = ()
        self._clean_lidar: tuple[CleanLidarScan, ...] = ()
        self._clean_imu: tuple[CleanImuSample, ...] = ()
        self._clean_wheel_encoder: tuple[CleanWheelEncoderSample, ...] = ()
        self._clean_odometry: tuple[CleanOdometryReference, ...] = ()
        self._pending_samples: dict[str, list[SensorObservation]] = {}
        self._latest_published: dict[str, SensorObservation] = {}
        self._last_limited = _STOP
        self._human_commands: tuple[
            tuple[HumanMotion, ...], tuple[HumanMotion, ...]
        ] = ((), ())
        # Internal simulator-only D15a interaction/deadlock state (NEVER exposed to Observation).
        self._deadlock_xy_history: list[tuple[float, float]] = []
        self._deadlock_vel_history: list[tuple[float, float]] = []
        self._deadlock_goal_dist_history: list[float] = []
        self._deadlock_best_goal_dist_m: float = float("inf")
        self._deadlock_progress_freeze_ticks: int = 0
        self._deadlock_temp_blockage_ns: int = 0
        self._deadlock_mutual_standoff_ns: int = 0
        self._deadlock_stagnation_ns: int = 0
        self._deadlock_oscillation_ns: int = 0

    def _require_loaded(self) -> _Loaded:
        if self._closed:
            raise SimulationError("simulation is closed")
        if self._loaded is None:
            raise SimulationError("load a configuration first")
        return self._loaded

    def load(self, config: DictConfig) -> None:
        if self._closed:
            raise SimulationError("simulation is closed")
        resolved = OmegaConf.create(
            OmegaConf.to_container(config, resolve=True, throw_on_missing=True)
        )
        built = build_world(resolved, mjcf_root=self._mjcf_root)
        episode = built.episode
        timing = timing_from_config(resolved, episode)
        if self._human_backend is not None:
            if resolved.humans.backend != self._human_backend.backend_id:
                raise ConfigurationError(
                    "humans.backend does not match the injected backend"
                )
            timing.human_control_due(0)
        profile = resolved.scenarios.human_profile
        human_limits = HumanMotionLimits(
            profile.max_speed_mps, profile.max_acceleration_mps2
        )
        drive = drive_from_config(resolved)
        sensors = require_type(
            OmegaConf.select(
                resolved, "simulation.observation_sensors", default=OmegaConf.create([])
            ),
            ListConfig,
            "observation_sensors",
        )
        if any(sensor not in _KNOWN_SENSORS for sensor in sensors):
            raise ConfigurationError(
                "observation_sensors must be selected from depth, imu, lidar, odometry, wheel_encoder"
            )
        unique(sensors, "observation_sensors")
        slots = tuple(
            SensorSlot(sensor, "missing", reason="capability_unavailable")
            for sensor in sorted(sensors)
        )
        goal_tolerance = positive(
            OmegaConf.select(resolved, "experiments.goal_tolerance_m", default=0.1),
            "goal_tolerance_m",
        )
        goal_strict = bool(
            OmegaConf.select(
                resolved, "experiments.goal_strict_inequality", default=False
            )
        )
        terminate_deadlock = bool(
            OmegaConf.select(
                resolved, "experiments.terminate_on_deadlock", default=False
            )
        )
        progress_win_ns = round(
            positive(
                OmegaConf.select(
                    resolved, "experiments.deadlock_progress_window_s", default=3.0
                ),
                "deadlock_progress_window_s",
            )
            * NS_PER_SECOND
        )
        progress_eps_m = positive(
            OmegaConf.select(
                resolved, "experiments.deadlock_progress_eps_m", default=0.05
            ),
            "deadlock_progress_eps_m",
        )
        escalation_ns = round(
            positive(
                OmegaConf.select(
                    resolved, "experiments.deadlock_escalation_s", default=5.0
                ),
                "deadlock_escalation_s",
            )
            * NS_PER_SECOND
        )
        human_moving_speed = positive(
            OmegaConf.select(
                resolved, "experiments.human_moving_speed_mps", default=0.05
            ),
            "human_moving_speed_mps",
        )
        conflict_ttc_s = positive(
            OmegaConf.select(
                resolved, "experiments.conflict_ttc_horizon_s", default=8.0
            ),
            "conflict_ttc_horizon_s",
        )
        path_conflict_m = positive(
            OmegaConf.select(
                resolved, "experiments.path_conflict_margin_m", default=0.60
            ),
            "path_conflict_margin_m",
        )
        immediate_block_m = positive(
            OmegaConf.select(
                resolved, "experiments.immediate_block_clearance_m", default=0.60
            ),
            "immediate_block_clearance_m",
        )
        collision = self._adapter.load(built, drive)
        obstacles = collision.obstacles() if self._human_backend is not None else ()
        OmegaConf.set_readonly(resolved, True)
        self._loaded = _Loaded(
            resolved,
            episode,
            built,
            timing,
            drive,
            collision,
            slots,
            goal_tolerance,
            human_limits,
            obstacles,
            goal_strict_inequality=goal_strict,
            terminate_on_deadlock=terminate_deadlock,
            deadlock_progress_window_ns=progress_win_ns,
            deadlock_progress_eps_m=progress_eps_m,
            deadlock_escalation_ns=escalation_ns,
            human_moving_speed_mps=human_moving_speed,
            conflict_ttc_horizon_s=conflict_ttc_s,
            path_conflict_margin_m=path_conflict_m,
            immediate_block_clearance_m=immediate_block_m,
        )
        self._metadata = self._truth = self._observation = None
        self._captured_depth = ()
        self._clean_depth = ()
        self._clean_lidar = ()
        self._clean_imu = ()
        self._clean_wheel_encoder = ()
        self._clean_odometry = ()
        self._pending_samples = {}
        self._latest_published = {}
        self._last_limited = _STOP
        self._human_commands = ((), ())
        self._reset_deadlock_monitor()

    def reset(
        self, seed: int | None = None, scenario: str | None = None
    ) -> Observation:
        loaded = self._require_loaded()
        if scenario is not None and scenario != loaded.episode.scenario_id:
            raise ConfigurationError(
                "load a configuration for the requested scenario before reset"
            )
        seed = loaded.episode.episode_seed if seed is None else uint64(seed)
        episode = replace(loaded.episode, episode_seed=seed)
        config = OmegaConf.merge(loaded.config, {"seed": seed})
        yaml = OmegaConf.to_yaml(config, resolve=True, sort_keys=True)
        commit, dirty = _git_provenance(MJCF_ROOT.parents[1])
        header = EpisodeMetadata(
            self._run_id,
            self._ordinal,
            episode,
            sha256(yaml.encode()).hexdigest(),
            commit,
            dirty,
        )
        profile = loaded.world.depth_camera
        depth_stream = (
            DepthStreamMetadata(
                profile,
                derive_seed(seed, "sensor", "sensor.depth"),
                DEPTH_MODEL_VERSION,
                DEPTH_SENSOR_ID,
                DEPTH_FRAME_ID,
                latency_ns=profile.latency_ns,
                translation_in_base_m=(
                    *DEPTH_OPTICAL_OFFSET_XY_M,
                    mecanum_sensor_heights(loaded.config)[1],
                ),
                rotation_optical_to_base=depth_optical_rotation(
                    profile.upward_pitch_deg
                ),
            )
            if profile is not None
            else None
        )
        lidar_profile = loaded.world.lidar
        lidar_stream = (
            LidarStreamMetadata(
                lidar_profile,
                derive_seed(seed, "sensor", "sensor.lidar"),
                LIDAR_MODEL_VERSION,
                LIDAR_SENSOR_ID,
                LIDAR_FRAME_ID,
                latency_ns=lidar_profile.latency_ns,
            )
            if lidar_profile is not None
            else None
        )
        imu_profile = loaded.world.imu
        imu_stream = (
            ImuStreamMetadata(
                imu_profile,
                derive_seed(seed, "sensor", "sensor.imu"),
                IMU_MODEL_VERSION,
                IMU_SENSOR_ID,
                IMU_FRAME_ID,
                gravity_convention=imu_profile.gravity_convention,
                latency_ns=imu_profile.latency_ns,
            )
            if imu_profile is not None
            else None
        )
        enc_profile = loaded.world.wheel_encoder
        wheel_encoder_stream = (
            WheelEncoderStreamMetadata(
                enc_profile,
                derive_seed(seed, "sensor", "sensor.wheel_encoder"),
                WHEEL_ENCODER_MODEL_VERSION,
                WHEEL_ENCODER_SENSOR_ID,
                WHEEL_ENCODER_FRAME_ID,
                latency_ns=enc_profile.latency_ns,
            )
            if enc_profile is not None
            else None
        )
        odom_profile = loaded.world.odometry
        odometry_stream = (
            OdometryStreamMetadata(
                odom_profile,
                ODOMETRY_MODEL_VERSION,
                ODOMETRY_SENSOR_ID,
                ODOMETRY_FRAME_ID,
                latency_ns=odom_profile.latency_ns,
            )
            if odom_profile is not None
            else None
        )
        available_ids = set()
        if depth_stream is not None:
            available_ids.add(DEPTH_SENSOR_ID)
        if lidar_stream is not None:
            available_ids.add(LIDAR_SENSOR_ID)
        if imu_stream is not None:
            available_ids.add(IMU_SENSOR_ID)
        if wheel_encoder_stream is not None:
            available_ids.add(WHEEL_ENCODER_SENSOR_ID)
        if odometry_stream is not None:
            available_ids.add(ODOMETRY_SENSOR_ID)
        requested_ids = {slot.sensor_id for slot in loaded.sensor_slots}
        tracked_sensors = tuple(
            sensor
            for sensor in _KNOWN_SENSORS
            if sensor in _UNAVAILABLE_SENSORS or sensor in requested_ids
        )
        metadata = SimulationMetadata(
            episode=header,
            resolved_config=yaml,
            model_sha256=sha256(loaded.world.mjcf.encode()).hexdigest(),
            mjcf_source_sha256=loaded.world.source_sha256,
            engine_version=self._adapter.version,
            python_version=python_version(),
            project_version=version("narrow-nav"),
            engine_seed=derive_seed(seed, "engine"),
            timing=loaded.timing,
            clocks=loaded.timing.clocks(0),
            unavailable_sensors=tuple(
                sensor
                for sensor in tracked_sensors
                if sensor not in available_ids
            ),
            depth_stream=depth_stream,
            lidar_stream=lidar_stream,
            imu_stream=imu_stream,
            wheel_encoder_stream=wheel_encoder_stream,
            odometry_stream=odometry_stream,
            human_motion_mode="stationary"
            if self._human_backend is None
            else "kinematic",
            human_backend_id=None
            if self._human_backend is None
            else self._human_backend.backend_id,
            human_backend_version=None
            if self._human_backend is None
            else self._human_backend.backend_version,
            human_backend_seed=None
            if self._human_backend is None
            else derive_seed(seed, "human_backend"),
            not_observable_solver=getattr(self._adapter, "not_observable_solver", ()),
        )
        self._ordinal += 1
        self._metadata = metadata
        self._truth = self._observation = None
        self._captured_depth = ()
        self._clean_depth = ()
        self._clean_lidar = ()
        self._clean_imu = ()
        self._clean_wheel_encoder = ()
        self._clean_odometry = ()
        self._pending_samples = {}
        self._latest_published = {}
        self._last_limited = _STOP
        self._human_commands = ((), ())
        self._reset_deadlock_monitor()
        try:
            seeds_list = []
            if depth_stream is not None:
                seeds_list.append(SensorSeed(DEPTH_SENSOR_ID, depth_stream.seed))
            if lidar_stream is not None:
                seeds_list.append(SensorSeed(LIDAR_SENSOR_ID, lidar_stream.seed))
            if imu_stream is not None:
                seeds_list.append(SensorSeed(IMU_SENSOR_ID, imu_stream.seed))
            if wheel_encoder_stream is not None:
                seeds_list.append(
                    SensorSeed(WHEEL_ENCODER_SENSOR_ID, wheel_encoder_stream.seed)
                )
            snapshot = require_type(
                self._adapter.reset(
                    loaded.world, header, metadata.engine_seed, tuple(seeds_list)
                ),
                AdapterSnapshot,
                "reset snapshot",
            )
            truth = snapshot.ground_truth
            self._validate_truth(loaded, header, 0, truth)
            if self._goal_reached(loaded, truth):
                raise SimulationError("initial state already satisfies the goal")
            observation, _ = self._make_observation(loaded, snapshot, -1)
        except Exception as exc:
            self._fail("reset_failed", 0, exc)
            raise
        zero = tuple(
            HumanMotion(human.entity_id, _HUMAN_STOP, truth.stamp.timestamp)
            for human in truth.humans
        )
        if self._human_backend is not None:
            try:
                self._human_backend.reset(
                    HumanBackendConfig(
                        OmegaConf.to_container(loaded.config.humans, resolve=True),
                        loaded.timing.human_control_dt_ns,
                        positive(
                            loaded.config.humans.get("goal_tolerance_m", 0.1),
                            "humans.goal_tolerance_m",
                        ),
                        loaded.human_limits.max_acceleration_mps2,
                        max_speed_mps=loaded.human_limits.max_speed_mps,
                        planar_world=loaded.collision.planar_world(),
                    ),
                    metadata.human_backend_seed,
                    tuple(human.entity_id for human in truth.humans),
                )
            except Exception as exc:
                self._fail("human_backend_reset_failed", 0, exc)
                raise
            if (
                loaded.world.human_collider_mode == "articulated"
                and getattr(self._human_backend, "behavior", None) is not None
                and hasattr(self._adapter, "set_human_pose_controls")
            ):
                self._adapter.set_human_pose_controls(yaw_offsets_rad={})
        self._seed_deadlock_monitor(loaded, truth)
        self._human_commands = (zero, zero)
        self._truth, self._observation = truth, observation
        self._captured_depth = tuple(
            sample
            for sample in snapshot.sensor_samples
            if sample.sensor_id == DEPTH_SENSOR_ID
        )
        self._clean_depth = snapshot.clean_depth
        self._clean_lidar = snapshot.clean_lidar
        self._clean_imu = snapshot.clean_imu
        self._clean_wheel_encoder = snapshot.clean_wheel_encoder
        self._clean_odometry = snapshot.clean_odometry
        self._metadata = replace(metadata, last_valid_tick=0)
        return observation

    def _make_observation(
        self, loaded: _Loaded, snapshot: AdapterSnapshot, start_time_ns: int
    ) -> tuple[Observation, tuple[SensorObservation, ...]]:
        stamp = snapshot.ground_truth.stamp
        obs_time_ns = stamp.timestamp.time_ns
        depth_profile = loaded.world.depth_camera
        lidar_profile = loaded.world.lidar
        imu_profile = loaded.world.imu
        enc_profile = loaded.world.wheel_encoder
        odom_profile = loaded.world.odometry
        if (
            depth_profile is None
            and lidar_profile is None
            and imu_profile is None
            and enc_profile is None
            and odom_profile is None
        ):
            return Observation(stamp, loaded.sensor_slots), ()

        depth_samples = tuple(
            s for s in snapshot.sensor_samples if s.sensor_id == DEPTH_SENSOR_ID
        )
        lidar_samples = tuple(
            s for s in snapshot.sensor_samples if s.sensor_id == LIDAR_SENSOR_ID
        )
        imu_samples = tuple(
            s for s in snapshot.sensor_samples if s.sensor_id == IMU_SENSOR_ID
        )
        enc_samples = tuple(
            s for s in snapshot.sensor_samples if s.sensor_id == WHEEL_ENCODER_SENSOR_ID
        )
        odom_samples = tuple(
            s for s in snapshot.sensor_samples if s.sensor_id == ODOMETRY_SENSOR_ID
        )
        if len(depth_samples) + len(lidar_samples) + len(imu_samples) + len(
            enc_samples
        ) + len(odom_samples) != len(snapshot.sensor_samples):
            raise ContractError("unexpected sensor_id in adapter snapshot")

        if depth_profile is not None:
            indices = range(
                depth_profile.captures_through(start_time_ns),
                depth_profile.captures_through(obs_time_ns),
            )
            clean_frames = snapshot.clean_depth
            if len(depth_samples) != len(indices) or len(clean_frames) != len(indices):
                raise ContractError("depth capture count does not match its schedule")
            shape = depth_profile.output_shape
            source = "d435i_noisy" if depth_profile.noise.enabled else "d435i_ideal"
            for index, sample, clean in zip(
                indices, depth_samples, clean_frames, strict=True
            ):
                if (
                    sample.sensor_id != DEPTH_SENSOR_ID
                    or sample.source != source
                    or sample.frame_id != clean.frame_id
                    or sample.frame_id != DEPTH_FRAME_ID
                    or sample.sample_index != clean.sample_index
                    or sample.sample_index != index
                    or sample.capture_time_ns != clean.capture_time_ns
                    or sample.capture_time_ns
                    != depth_profile.capture_time_ns(
                        index, loaded.episode.physics_dt_ns
                    )
                    or sample.available_time_ns
                    != sample.capture_time_ns + depth_profile.latency_ns
                    or sample.payload is None
                    or sample.payload.shape != shape
                    or sample.payload.valid_mask is None
                    or clean.payload.shape != shape
                    or sample.payload is clean.payload
                    or (sample.rgb is None) != (depth_profile.rgb is None)
                    or (
                        sample.rgb is not None
                        and (sample.rgb.width, sample.rgb.height)
                        != (depth_profile.rgb.width, depth_profile.rgb.height)
                    )
                ):
                    raise ContractError("invalid D435i capture pair")
            self._pending_samples.setdefault(DEPTH_SENSOR_ID, []).extend(depth_samples)
        elif depth_samples or snapshot.clean_depth:
            raise ContractError("unexpected depth samples without configured D435i")

        if lidar_profile is not None:
            period = lidar_profile.period_ns
            indices = range(start_time_ns // period + 1, obs_time_ns // period + 1)
            clean_scans = snapshot.clean_lidar
            if len(lidar_samples) != len(indices) or len(clean_scans) != len(indices):
                raise ContractError("lidar capture count does not match its schedule")
            shape = (lidar_profile.num_rays,)
            source = "lidar_2d_noisy" if lidar_profile.noise.enabled else "lidar_2d_ideal"
            for index, sample, clean in zip(
                indices, lidar_samples, clean_scans, strict=True
            ):
                if (
                    sample.sensor_id != LIDAR_SENSOR_ID
                    or sample.source != source
                    or sample.frame_id != clean.frame_id
                    or sample.frame_id != LIDAR_FRAME_ID
                    or sample.sample_index != clean.sample_index
                    or sample.sample_index != index
                    or sample.capture_time_ns != clean.capture_time_ns
                    or sample.capture_time_ns != index * period
                    or sample.available_time_ns
                    != sample.capture_time_ns + lidar_profile.latency_ns
                    or sample.payload is None
                    or sample.payload.shape != shape
                    or sample.payload.valid_mask is None
                    or clean.payload.shape != shape
                    or sample.payload is clean.payload
                ):
                    raise ContractError("invalid LiDAR capture pair")
            self._pending_samples.setdefault(LIDAR_SENSOR_ID, []).extend(lidar_samples)
        elif lidar_samples or snapshot.clean_lidar:
            raise ContractError("unexpected lidar samples without configured LiDAR")

        if imu_profile is not None:
            period = imu_profile.period_ns
            indices = range(start_time_ns // period + 1, obs_time_ns // period + 1)
            clean_imu = snapshot.clean_imu
            if len(imu_samples) != len(indices) or len(clean_imu) != len(indices):
                raise ContractError("imu capture count does not match its schedule")
            source = "imu_6axis_noisy" if imu_profile.noise.enabled else "imu_6axis_ideal"
            for index, sample, clean in zip(
                indices, imu_samples, clean_imu, strict=True
            ):
                if (
                    sample.sensor_id != IMU_SENSOR_ID
                    or sample.source != source
                    or sample.frame_id != clean.frame_id
                    or sample.frame_id != IMU_FRAME_ID
                    or sample.sample_index != clean.sample_index
                    or sample.sample_index != index
                    or sample.capture_time_ns != clean.capture_time_ns
                    or sample.capture_time_ns != index * period
                    or sample.available_time_ns
                    != sample.capture_time_ns + imu_profile.latency_ns
                    or sample.payload is None
                    or sample.payload.shape != (6,)
                    or clean.payload.shape != (6,)
                    or sample.payload is clean.payload
                ):
                    raise ContractError("invalid IMU capture pair")
            self._pending_samples.setdefault(IMU_SENSOR_ID, []).extend(imu_samples)
        elif imu_samples or snapshot.clean_imu:
            raise ContractError("unexpected IMU samples without configured IMU")

        if enc_profile is not None:
            period = enc_profile.period_ns
            indices = range(start_time_ns // period + 1, obs_time_ns // period + 1)
            clean_enc = snapshot.clean_wheel_encoder
            if len(enc_samples) != len(indices) or len(clean_enc) != len(indices):
                raise ContractError(
                    "wheel_encoder capture count does not match its schedule"
                )
            wheel_shape = (len(loaded.drive.wheels),)
            source = (
                "wheel_encoder_noisy"
                if enc_profile.noise.enabled
                else "wheel_encoder_ideal"
            )
            for index, sample, clean in zip(
                indices, enc_samples, clean_enc, strict=True
            ):
                if (
                    sample.sensor_id != WHEEL_ENCODER_SENSOR_ID
                    or sample.source != source
                    or sample.frame_id != clean.frame_id
                    or sample.frame_id != WHEEL_ENCODER_FRAME_ID
                    or sample.sample_index != clean.sample_index
                    or sample.sample_index != index
                    or sample.capture_time_ns != clean.capture_time_ns
                    or sample.capture_time_ns != index * period
                    or sample.available_time_ns
                    != sample.capture_time_ns + enc_profile.latency_ns
                    or sample.payload is None
                    or sample.payload.shape != wheel_shape
                    or clean.payload.shape != wheel_shape
                    or sample.payload is clean.payload
                ):
                    raise ContractError("invalid wheel_encoder capture pair")
            self._pending_samples.setdefault(WHEEL_ENCODER_SENSOR_ID, []).extend(
                enc_samples
            )
        elif enc_samples or snapshot.clean_wheel_encoder:
            raise ContractError(
                "unexpected wheel_encoder samples without configured wheel_encoder"
            )

        if odom_profile is not None:
            period = odom_profile.period_ns
            indices = range(start_time_ns // period + 1, obs_time_ns // period + 1)
            clean_odom = snapshot.clean_odometry
            if len(odom_samples) != len(indices) or len(clean_odom) != len(indices):
                raise ContractError(
                    "odometry capture count does not match its schedule"
                )
            for index, sample, clean in zip(
                indices, odom_samples, clean_odom, strict=True
            ):
                if (
                    sample.sensor_id != ODOMETRY_SENSOR_ID
                    or sample.source != "mecanum_ekf_odom"
                    or sample.frame_id != clean.frame_id
                    or sample.frame_id != ODOMETRY_FRAME_ID
                    or sample.sample_index != clean.sample_index
                    or sample.sample_index != index
                    or sample.capture_time_ns != clean.capture_time_ns
                    or sample.capture_time_ns != index * period
                    or sample.available_time_ns
                    != sample.capture_time_ns + odom_profile.latency_ns
                    or sample.payload is None
                    or sample.payload.shape != (ODOMETRY_PAYLOAD_SIZE,)
                    or clean.payload.shape != (6,)
                    or sample.payload is clean.payload
                ):
                    raise ContractError("invalid odometry capture pair")
            self._pending_samples.setdefault(ODOMETRY_SENSOR_ID, []).extend(
                odom_samples
            )
        elif odom_samples or snapshot.clean_odometry:
            raise ContractError(
                "unexpected odometry samples without configured odometry"
            )

        # Release strictly causal samples with available_time_ns <= obs_time_ns.
        newly_available: list[SensorObservation] = []
        active_profiles = {}
        if depth_profile is not None:
            active_profiles[DEPTH_SENSOR_ID] = depth_profile
        if lidar_profile is not None:
            active_profiles[LIDAR_SENSOR_ID] = lidar_profile
        if imu_profile is not None:
            active_profiles[IMU_SENSOR_ID] = imu_profile
        if enc_profile is not None:
            active_profiles[WHEEL_ENCODER_SENSOR_ID] = enc_profile
        if odom_profile is not None:
            active_profiles[ODOMETRY_SENSOR_ID] = odom_profile

        for sensor_id in sorted(active_profiles):
            queue = self._pending_samples.get(sensor_id, [])
            ready = [s for s in queue if s.available_time_ns <= obs_time_ns]
            still_pending = [s for s in queue if s.available_time_ns > obs_time_ns]
            self._pending_samples[sensor_id] = still_pending
            if ready:
                newly_available.extend(ready)
                self._latest_published[sensor_id] = ready[-1]

        slots = []
        for slot in loaded.sensor_slots:
            sid = slot.sensor_id
            if sid not in active_profiles:
                slots.append(slot)
                continue
            latest = self._latest_published.get(sid)
            if latest is None:
                slots.append(
                    SensorSlot(sid, "missing", reason="awaiting_initial_sample")
                )
                continue
            if latest.status == "invalid":
                slots.append(
                    SensorSlot(
                        sid, "invalid", reason=latest.reason or "invalid_sensor_sample"
                    )
                )
                continue
            stale_limit = active_profiles[sid].stale_after_ns
            if (
                stale_limit is not None
                and obs_time_ns - latest.capture_time_ns > stale_limit
            ):
                slots.append(SensorSlot(sid, "stale", reason="sample_expired"))
            else:
                slots.append(SensorSlot(sid, "valid", latest))
        return Observation(stamp, tuple(slots)), tuple(newly_available)

    @staticmethod
    def _validate_truth(
        loaded: _Loaded, header: EpisodeMetadata, tick: int, truth: GroundTruthState
    ) -> None:
        if truth.stamp != header.stamp(tick):
            raise ContractError("adapter snapshot must match the episode stamp")
        scene = loaded.world.scene
        if truth.entity_ids != (
            scene.robot.entity_id,
            *(human.entity_id for human in scene.humans),
        ):
            raise ContractError("adapter snapshot must match the configured actor IDs")

    @staticmethod
    def _goal_reached(loaded: _Loaded, truth: GroundTruthState) -> bool:
        pose, goal = truth.robot.pose, loaded.world.scene.robot.goal
        distance = hypot(pose.x - goal.x, pose.y - goal.y)
        if loaded.goal_strict_inequality:
            return distance < loaded.goal_tolerance_m
        return distance <= loaded.goal_tolerance_m

    def _reset_deadlock_monitor(self) -> None:
        self._deadlock_xy_history = []
        self._deadlock_vel_history = []
        self._deadlock_goal_dist_history = []
        self._deadlock_best_goal_dist_m = float("inf")
        self._deadlock_progress_freeze_ticks = 0
        self._deadlock_temp_blockage_ns = 0
        self._deadlock_mutual_standoff_ns = 0
        self._deadlock_stagnation_ns = 0
        self._deadlock_oscillation_ns = 0

    def _seed_deadlock_monitor(
        self, loaded: _Loaded, truth: GroundTruthState
    ) -> None:
        self._reset_deadlock_monitor()
        rx, ry = truth.robot.pose.x, truth.robot.pose.y
        gx, gy = loaded.world.scene.robot.goal.x, loaded.world.scene.robot.goal.y
        d0 = hypot(gx - rx, gy - ry)
        self._deadlock_xy_history = [(rx, ry)]
        self._deadlock_vel_history = [(0.0, 0.0)]
        self._deadlock_goal_dist_history = [d0]
        self._deadlock_best_goal_dist_m = d0

    @staticmethod
    def _ttc_to_disk(
        rel_x: float, rel_y: float, rvx: float, rvy: float, combined_radius_m: float
    ) -> float | None:
        c = rel_x * rel_x + rel_y * rel_y - combined_radius_m * combined_radius_m
        if c <= 0.0:
            return 0.0
        a = rvx * rvx + rvy * rvy
        if a <= 1e-12:
            return None
        b = rel_x * rvx + rel_y * rvy
        if b >= 0.0:
            return None
        disc = b * b - a * c
        if disc < 0.0:
            return None
        tau = (-b - disc**0.5) / a
        return tau if tau >= 0.0 else None

    def _update_deadlock_monitor(
        self, loaded: _Loaded, truth: GroundTruthState
    ) -> bool:
        """Simulator-internal D15a interaction-state & deadlock monitor (never exposed to Observation).

        Standing still alone NEVER triggers deadlock. Intentional waits while a conflicting
        human is actively moving/clearing are allowed indefinitely up to Hard Timeout.
        """
        dt_ns = loaded.timing.robot_control_dt_ns
        win_ticks = max(2, round(loaded.deadlock_progress_window_ns / dt_ns))
        rx, ry = truth.robot.pose.x, truth.robot.pose.y
        r_vel_w = body_velocity_to_world(truth.robot.velocity, truth.robot.pose)
        rvx, rvy = r_vel_w.linear_x, r_vel_w.linear_y
        spd = hypot(rvx, rvy)
        gx, gy = loaded.world.scene.robot.goal.x, loaded.world.scene.robot.goal.y
        rem = hypot(gx - rx, gy - ry)

        if not self._deadlock_xy_history:
            self._seed_deadlock_monitor(loaded, truth)
        self._deadlock_xy_history.append((rx, ry))
        self._deadlock_vel_history.append((rvx, rvy))
        self._deadlock_goal_dist_history.append(rem)
        max_keep = win_ticks + 1
        if len(self._deadlock_xy_history) > max_keep:
            self._deadlock_xy_history = self._deadlock_xy_history[-max_keep:]
            self._deadlock_vel_history = self._deadlock_vel_history[-max_keep:]
            self._deadlock_goal_dist_history = self._deadlock_goal_dist_history[-max_keep:]

        if (self._deadlock_best_goal_dist_m - rem) > loaded.deadlock_progress_eps_m:
            self._deadlock_best_goal_dist_m = rem
            self._deadlock_progress_freeze_ticks = 0
        else:
            self._deadlock_progress_freeze_ticks += 1

        window_path_m = sum(
            hypot(b[0] - a[0], b[1] - a[1])
            for a, b in pairwise(self._deadlock_xy_history)
        )
        net_disp_m = hypot(
            self._deadlock_xy_history[-1][0] - self._deadlock_xy_history[0][0],
            self._deadlock_xy_history[-1][1] - self._deadlock_xy_history[0][1],
        )
        net_goal_progress_m = self._deadlock_goal_dist_history[0] - rem

        reversals = 0
        prev_nz: tuple[float, float] | None = None
        for vx_i, vy_i in self._deadlock_vel_history:
            if hypot(vx_i, vy_i) >= 0.05:
                if prev_nz is not None and (vx_i * prev_nz[0] + vy_i * prev_nz[1]) < -1e-4:
                    reversals += 1
                prev_nz = (vx_i, vy_i)
        efficiency = (net_disp_m / window_path_m) if window_path_m > 1e-6 else 1.0
        oscillation_detected = (
            window_path_m >= 0.30
            and net_goal_progress_m < 0.08
            and (reversals >= 2 or efficiency < 0.35)
        )

        # Evaluate corridor/TTC human conflict (NO 4.0 m fixed cutoff).
        ugx, ugy = ((gx - rx) / rem, (gy - ry) / rem) if rem > 1e-6 else (1.0, 0.0)
        r_robot = float(loaded.world.scene.robot.radius_m)
        r_human = float(loaded.config.scenarios.human_profile.radius_m)
        r_sum = r_robot + r_human

        human_conflict = False
        moving_conflict = False
        stalled_conflict = False
        for human in truth.humans:
            hx, hy = human.pose.x, human.pose.y
            hvx, hvy = human.velocity.linear_x, human.velocity.linear_y
            h_spd = hypot(hvx, hvy)
            rel_x, rel_y = hx - rx, hy - ry
            d_e = hypot(rel_x, rel_y) - r_sum

            s_along = rel_x * ugx + rel_y * ugy
            s_perp = abs(-rel_x * ugy + rel_y * ugx)
            in_corridor_strip = (
                -0.30 <= s_along <= rem + 0.50
                and s_perp <= r_sum + loaded.path_conflict_margin_m
            )
            tau = self._ttc_to_disk(rel_x, rel_y, hvx - rvx, hvy - rvy, r_sum + 0.25)
            ttc_conflict = tau is not None and tau <= loaded.conflict_ttc_horizon_s
            approaching_corridor = False
            if h_spd >= loaded.human_moving_speed_mps:
                for t_probe in (1.0, 2.5, 4.5, min(6.5, loaded.conflict_ttc_horizon_s)):
                    px = hx + hvx * t_probe - rx
                    py = hy + hvy * t_probe - ry
                    pa = px * ugx + py * ugy
                    pp = abs(-px * ugy + py * ugx)
                    if (
                        -0.30 <= pa <= rem + 0.50
                        and pp <= r_sum + loaded.path_conflict_margin_m
                    ):
                        approaching_corridor = True
                        break
            immediate_block = d_e <= loaded.immediate_block_clearance_m

            if in_corridor_strip or ttc_conflict or approaching_corridor or immediate_block:
                human_conflict = True
                if h_spd >= loaded.human_moving_speed_mps:
                    moving_conflict = True
                else:
                    stalled_conflict = True

        # Check whether at least one local safe forward/avoiding motion exists.
        safe_action_avail = False
        if rem <= loaded.goal_tolerance_m:
            safe_action_avail = True
        else:
            theta_goal = atan2(gy - ry, gx - rx)
            wall_req = r_robot + 0.05
            for offset in _DEADLOCK_PROBE_ANGLES_RAD:
                ang = theta_goal + offset
                vx_p, vy_p = 0.30 * cos(ang), 0.30 * sin(ang)
                ok = True
                for t_p in (0.25, 0.60, 1.0):
                    step_scale = min(1.0, rem / max(0.30 * t_p, 1e-6))
                    dt_eff = t_p * step_scale
                    px, py = rx + vx_p * dt_eff, ry + vy_p * dt_eff
                    if not loaded.collision.contains(px, py, wall_req):
                        ok = False
                        break
                    for human in truth.humans:
                        hx_p = human.pose.x + human.velocity.linear_x * dt_eff
                        hy_p = human.pose.y + human.velocity.linear_y * dt_eff
                        if hypot(px - hx_p, py - hy_p) < r_sum + 0.05:
                            ok = False
                            break
                    if not ok:
                        break
                if ok:
                    safe_action_avail = True
                    break

        is_low_speed = spd < 0.05
        making_progress = (
            not is_low_speed
            and not oscillation_detected
            and (
                net_goal_progress_m >= loaded.deadlock_progress_eps_m
                or len(self._deadlock_xy_history) <= 4
                or self._deadlock_progress_freeze_ticks < win_ticks // 2
            )
        )

        if making_progress:
            self._deadlock_temp_blockage_ns = 0
            self._deadlock_mutual_standoff_ns = 0
            self._deadlock_stagnation_ns = 0
            self._deadlock_oscillation_ns = 0
            return False

        if oscillation_detected:
            self._deadlock_oscillation_ns += dt_ns
            self._deadlock_temp_blockage_ns = 0
            self._deadlock_mutual_standoff_ns = 0
            self._deadlock_stagnation_ns = 0
            return self._deadlock_oscillation_ns >= loaded.deadlock_escalation_ns

        if human_conflict and moving_conflict:
            # Intentional wait while conflicting human(s) are moving/clearing:
            # NEVER terminated online as deadlock (allowed up to Hard Timeout).
            self._deadlock_temp_blockage_ns = 0
            self._deadlock_mutual_standoff_ns = 0
            self._deadlock_stagnation_ns = 0
            self._deadlock_oscillation_ns = 0
            return False

        if (human_conflict and stalled_conflict and not moving_conflict) or not safe_action_avail:
            self._deadlock_temp_blockage_ns += dt_ns
            if human_conflict and stalled_conflict:
                self._deadlock_mutual_standoff_ns += dt_ns
            else:
                self._deadlock_mutual_standoff_ns = 0
            self._deadlock_stagnation_ns = 0
            self._deadlock_oscillation_ns = 0
            return (
                self._deadlock_mutual_standoff_ns >= loaded.deadlock_escalation_ns
                or self._deadlock_temp_blockage_ns >= round(loaded.deadlock_escalation_ns * 1.6)
            )

        # Open safe path + no human conflict + zero progress -> stagnation -> deadlock.
        self._deadlock_stagnation_ns += dt_ns
        self._deadlock_temp_blockage_ns = 0
        self._deadlock_mutual_standoff_ns = 0
        self._deadlock_oscillation_ns = 0
        return self._deadlock_stagnation_ns >= loaded.deadlock_escalation_ns

    def _fail(self, reason: str, tick: int, error: Exception) -> None:
        self._metadata = replace(
            self.get_metadata(),
            status="failed",
            end_reason=reason,
            failure_tick=tick,
            failure=f"{type(error).__name__}: {error}",
            failure_traceback="".join(format_exception(error)),
        )

    def _human_motions(
        self, loaded: _Loaded, start: GroundTruthState
    ) -> tuple[tuple[HumanMotion, ...], tuple[HumanMotion, ...]]:
        stamp = start.stamp.timestamp
        requested, limited = self._human_commands
        if self._human_backend is None or not loaded.timing.human_control_due(
            stamp.tick
        ):
            return (
                tuple(replace(motion, timestamp=stamp) for motion in requested),
                tuple(replace(motion, timestamp=stamp) for motion in limited),
            )
        context = HumanContext.from_ground_truth(
            start,
            robot_radius_m=loaded.world.scene.robot.radius_m,
            human_radius_m=loaded.config.scenarios.human_profile.radius_m,
            obstacles=loaded.human_obstacles,
        )
        requested = self._human_backend.propose(context)
        validate_human_requests(
            requested,
            stamp,
            entity_ids=tuple(human.entity_id for human in start.humans),
        )
        if (
            loaded.world.human_collider_mode == "articulated"
            and hasattr(self._adapter, "set_human_pose_controls")
        ):
            behavior = getattr(self._human_backend, "behavior", None)
            intents = getattr(behavior, "last_intents", ()) if behavior is not None else ()
            if intents:
                self._adapter.set_human_pose_controls(
                    yaw_offsets_rad={
                        intent.entity_id: float(intent.shoulder_yaw_offset_rad)
                        for intent in intents
                    }
                )
        return requested, tuple(
            replace(
                motion,
                velocity=loaded.human_limits.limit(
                    motion.velocity,
                    previous.velocity,
                    loaded.timing.human_control_dt_ns,
                ),
            )
            for motion, previous in zip(requested, limited, strict=True)
        )

    def step(self, robot_action: RobotAction) -> SimulationStepResult:
        loaded = self._require_loaded()
        metadata = self.get_metadata()
        if metadata.status != "running":
            raise SimulationError("episode is closed; reset before stepping again")
        start = self.get_ground_truth()
        require_type(robot_action, RobotAction, "robot_action")
        if (
            robot_action.entity_id != start.robot.entity_id
            or robot_action.timestamp != start.stamp.timestamp
        ):
            raise ContractError(
                "robot action must match the current robot and timestamp"
            )
        tick = start.stamp.timestamp.tick + 1
        velocity = loaded.drive.limit(
            robot_action.velocity,
            self._last_limited,
            loaded.timing.robot_control_dt_ns / NS_PER_SECOND,
        )
        try:
            human_requests, human_limits = self._human_motions(loaded, start)
        except Exception as exc:
            self._fail("human_backend_failed", tick, exc)
            raise
        requested = MotionBatch(start.stamp, robot_action, human_requests)
        limited = MotionBatch(
            start.stamp, replace(robot_action, velocity=velocity), human_limits
        )
        try:
            advance = require_type(
                self._adapter.advance(limited), AdapterStepResult, "adapter step"
            )
            truth = advance.snapshot.ground_truth
            self._validate_truth(loaded, metadata.episode, tick, truth)
            speed_bound = (
                loaded.human_limits.max_speed_mps
                * loaded.timing.robot_control_dt_ns
                / NS_PER_SECOND
            )
            if any(
                hypot(after.pose.x - before.pose.x, after.pose.y - before.pose.y)
                > speed_bound + GEOMETRY_TOLERANCE_M
                for before, after in zip(start.humans, truth.humans, strict=True)
            ):
                raise SimulationError(
                    "human displacement exceeds max speed for the control tick"
                )
            if (
                loaded.world.human_collider_mode == "articulated"
                and hasattr(self._adapter, "measure_clearance")
            ):
                clearance = self._adapter.measure_clearance()
            else:
                clearance = measure_clearance(loaded.collision, loaded.world.scene, truth)
            if self._human_backend is not None and any(
                distance is not None and distance < -GEOMETRY_TOLERANCE_M
                for distance in (clearance.human_wall_m, clearance.human_human_m)
            ):
                raise SimulationError(
                    "executed human footprints overlap solid geometry"
                )
            if advance.human_motion_blocked_substeps > loaded.timing.substeps_per_tick:
                raise ContractError(
                    "blocked human substeps exceed the control tick budget"
                )
            observation, published_samples = self._make_observation(
                loaded, advance.snapshot, start.stamp.timestamp.time_ns
            )
            deadlock_triggered = (
                self._update_deadlock_monitor(loaded, truth)
                if loaded.terminate_on_deadlock
                else False
            )
            reason = None
            if loaded.config.experiments.terminate_on_contact and any(
                event.kind in ("robot_wall", "robot_human")
                for event in advance.contacts
            ):
                reason = "robot_contact"
            elif self._goal_reached(loaded, truth):
                reason = "goal_reached"
            elif deadlock_triggered:
                reason = "deadlock_freezing"
            elif tick == metadata.episode.config.max_ticks:
                reason = "time_budget"
            result = SimulationStepResult(
                requested,
                limited,
                executed_motion(start, truth, advance.robot_delta_yaw),
                observation,
                truth,
                sensor_samples=published_samples,
                contacts=advance.contacts,
                terminated=reason in ("robot_contact", "goal_reached", "deadlock_freezing"),
                truncated=reason == "time_budget",
                end_reason=reason,
                clearance=clearance,
                human_motion_blocked_substeps=advance.human_motion_blocked_substeps,
            )
        except Exception as exc:
            self._fail("step_failed", tick, exc)
            raise
        self._last_limited = velocity
        self._human_commands = (human_requests, human_limits)
        self._truth, self._observation = truth, observation
        self._captured_depth = tuple(
            sample
            for sample in advance.snapshot.sensor_samples
            if sample.sensor_id == DEPTH_SENSOR_ID
        )
        self._clean_depth = advance.snapshot.clean_depth
        self._clean_lidar = advance.snapshot.clean_lidar
        self._clean_imu = advance.snapshot.clean_imu
        self._clean_wheel_encoder = advance.snapshot.clean_wheel_encoder
        self._clean_odometry = advance.snapshot.clean_odometry
        status = (
            "terminated"
            if result.terminated
            else "truncated"
            if result.truncated
            else "running"
        )
        self._metadata = replace(
            metadata,
            clocks=loaded.timing.clocks(tick),
            last_valid_tick=tick,
            status=status,
            end_reason=reason,
        )
        return result

    def stop(self) -> SimulationStepResult:
        truth = self.get_ground_truth()
        return self.step(
            RobotAction(truth.robot.entity_id, _STOP, truth.stamp.timestamp)
        )

    def get_observation(self) -> Observation:
        if self._observation is None:
            raise SimulationError("no valid observation; reset first")
        return self._observation

    def get_ground_truth(self) -> GroundTruthState:
        if self._truth is None:
            raise SimulationError("no valid ground truth; reset first")
        return self._truth

    def get_clean_depth(self) -> tuple[CleanDepthFrame, ...]:
        """Privileged frames captured at reset or during the last successful step."""
        self.get_ground_truth()
        return self._clean_depth

    def get_captured_depth(self) -> tuple[SensorObservation, ...]:
        """Archive frames from the last valid boundary, including pending captures."""
        self.get_ground_truth()
        return self._captured_depth

    def get_clean_lidar(self) -> tuple[CleanLidarScan, ...]:
        """Privileged noise-free LiDAR scans captured at reset or during the last step."""
        self.get_ground_truth()
        return self._clean_lidar

    def get_clean_imu(self) -> tuple[CleanImuSample, ...]:
        """Privileged noise-free IMU samples captured at reset or during the last step."""
        self.get_ground_truth()
        return self._clean_imu

    def get_clean_wheel_encoder(self) -> tuple[CleanWheelEncoderSample, ...]:
        """Privileged noise-free wheel encoder samples captured at reset or during the last step."""
        self.get_ground_truth()
        return self._clean_wheel_encoder

    def get_clean_odometry(self) -> tuple[CleanOdometryReference, ...]:
        """Privileged odom-epoch GT pose/twist references captured at reset or during the last step."""
        self.get_ground_truth()
        return self._clean_odometry

    def get_metadata(self) -> SimulationMetadata:
        if self._metadata is None:
            raise SimulationError("no episode metadata; reset first")
        return self._metadata

    def get_clearance(self) -> Clearance:
        loaded = self._require_loaded()
        self.get_ground_truth()
        if (
            loaded.world.human_collider_mode == "articulated"
            and hasattr(self._adapter, "measure_clearance")
        ):
            return self._adapter.measure_clearance()
        return measure_clearance(
            loaded.collision, loaded.world.scene, self.get_ground_truth()
        )

    def close(self) -> None:
        if not self._closed:
            self._adapter.close()
            self._loaded = self._metadata = self._truth = self._observation = None
            self._captured_depth = ()
            self._clean_depth = ()
            self._clean_lidar = ()
            self._clean_imu = ()
            self._clean_wheel_encoder = ()
            self._clean_odometry = ()
            self._closed = True
