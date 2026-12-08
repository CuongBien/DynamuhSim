"""Causal 10 Hz windows and offline labels from native episode archives."""

from dataclasses import asdict, dataclass, replace
from itertools import chain, pairwise
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from omegaconf import OmegaConf

from narrow_nav.core.types import Pose2D
from narrow_nav.evaluation.scenario_cards import fingerprint
from narrow_nav.navigation.trace import MPPITraceReader
from narrow_nav.perception.calibration import build_mecanum_calibration
from narrow_nav.perception.policy_view import PolicyObservationReader
from narrow_nav.perception.synchronizer import CausalSensorSynchronizer
from narrow_nav.perception.tracker import SensorHumanTracker, TrackerConfig
from narrow_nav.simulation.depth_config import DepthOutputConfig, depth_from_config
from narrow_nav.simulation.lidar_config import lidar_from_config
from narrow_nav.simulation.proprioception_config import (
    imu_from_config,
    odometry_from_config,
    wheel_encoder_from_config,
)
from narrow_nav.simulation.world_geometry import (
    Circle,
    Rectangle,
    RotatedRectangle,
    WorldCollision,
)

from .action_branching import _default_sync_specs
from .collection_plan import file_sha256
from .episode_archive import EpisodeObservations, iter_jsonl, read_json
from .ground_truth import load_gt_primitives_config, rasterize_gt_bev
from .m1_targets import build_m1_human_trajectory_target
from .proprioception import build_proprioception_feature
from .rgbd_preprocessing import RgbdPreprocessor, load_rgbd_preprocessing_config

CONFIG_ROOT = Path(__file__).resolve().parents[3] / "configs"


@dataclass(frozen=True, slots=True)
class WindowSpec:
    schema_version: int = 1
    grid_dt_ns: int = 100_000_000
    history_intervals: int = 20
    future_intervals: int = 30
    proprio_dim: int = 6
    rgbd: bool = True
    tracks: bool = True
    static_map: bool = False
    bev: bool = True

    def __post_init__(self):
        if (self.schema_version, self.grid_dt_ns, self.history_intervals, self.future_intervals) != (
            1, 100_000_000, 20, 30
        ):
            raise ValueError("window v1 uses 21 past observations, 20 intervals and 30 future steps")
        if self.proprio_dim not in (6, 16):
            raise ValueError("proprioception requires D6 or D16")

    @property
    def digest(self):
        configs = ("dataset/rgbd_preprocessing_v1.yaml", "dataset/gt_primitives_v1.yaml",
                   "perception/sync_tracking_v1.yaml")
        return fingerprint((asdict(self), {path: file_sha256(CONFIG_ROOT / path) for path in configs}))


def intervention_records(run):
    for path in sorted((run / "branches").glob("*.json")):
        for ordinal, branch in enumerate(read_json(path)["branches"]):
            if branch["data_regime"] == "interventional_counterfactual":
                yield path.name, ordinal, branch


def _interval_command(actions, start, stop, field):
    velocity = np.zeros(3)
    covered = 0
    for row in actions:
        overlap = min(row["end_time_ns"], stop) - max(row["start_time_ns"], start)
        if overlap > 0:
            twist = row[field]["robot"]["velocity"]
            velocity += overlap * np.array([twist["linear_x"], twist["linear_y"], twist["angular_z"]])
            covered += overlap
        if row["end_time_ns"] >= stop:
            break
    if covered != stop - start:
        raise ValueError(f"missing native {field} action for a valid window interval")
    return velocity / covered


def _history_commands(run, times):
    actions = list(iter_jsonl(run / "actions.jsonl"))
    return np.stack([_interval_command(actions, start, stop, "limited") for start, stop in pairwise(times)])


def load_inputs(run: Path, anchor_ns: int, spec: WindowSpec) -> dict:
    archive = EpisodeObservations(run)
    start = anchor_ns - spec.history_intervals * spec.grid_dt_ns
    if start < 0 or anchor_ns >= archive.manifest["terminal_time_ns"] or anchor_ns % spec.grid_dt_ns:
        raise ValueError("anchor is off-grid or outside the eligible natural history")
    times = np.arange(start, anchor_ns + 1, spec.grid_dt_ns, dtype=np.int64)
    sync = CausalSensorSynchronizer(_default_sync_specs(include_depth=True), retention_ns=400_000_000)
    streams = {sid: iter(archive.samples(sid)) for sid in sync.sensor_ids}
    pending = {sid: next(iterator, None) for sid, iterator in streams.items()}
    scene = archive.scene()
    cfg = OmegaConf.load(run / "resolved.yaml")
    calibration = build_mecanum_calibration(
        depth_config=depth_from_config(cfg), lidar_config=lidar_from_config(cfg), imu_config=imu_from_config(cfg),
        wheel_encoder_config=wheel_encoder_from_config(cfg), odometry_config=odometry_from_config(cfg),
        lidar_height_m=float(cfg.robots.lidar_height_m), depth_camera_height_m=float(cfg.robots.depth_camera_height_m),
    )
    tracker = SensorHumanTracker(calibration, TrackerConfig(enabled=True, use_depth_fusion=True)) if spec.tracks else None
    reader = PolicyObservationReader(
        episode_id="archive_window", mission_initial_pose_world=Pose2D(**scene["robot_initial_pose"]),
        mission_goal_world_xy=(scene["robot_goal"]["x"], scene["robot_goal"]["y"]),
        synchronizer=sync, calibration=calibration, tracker=tracker,
    )
    image_h, image_w = (256, 256)
    image_process = None
    if spec.rgbd:
        image_config = load_rgbd_preprocessing_config(CONFIG_ROOT / "dataset/rgbd_preprocessing_v1.yaml")
        image_h, image_w = image_config.model_image_shape
        geometry = DepthOutputConfig(width=image_w, height=image_h, mode="resize_nearest")
        image_process = RgbdPreprocessor.from_manifest(replace(image_config, geometry=geometry), run / "manifest.json")
    proprio, proprio_mask, pointgoal, pointgoal_mask, clock = [], [], [], [], []
    images, depths, masks, tracks, track_masks = [], [], [], [], []
    previous = None
    # Replay the tracker at its native policy rate so track state is independent of window start.
    dt = archive.manifest["native_control_dt_ns"]
    for stamp in range(0, anchor_ns + 1, dt):
        for sid, sample in pending.items():
            while sample is not None and sample.available_time_ns <= stamp:
                sync.ingest(sample)
                sample = next(streams[sid], None)
            pending[sid] = sample
        view = reader.build_view(stamp, tick=stamp // dt, past_actions=())
        if stamp < start or stamp % spec.grid_dt_ns:
            continue
        frame = sync.query(stamp)
        clock.append(frame.status_summary())
        odom, imu, wheel = (frame.sample(sid) for sid in ("odometry", "imu", "wheel_encoder"))
        valid = odom is not None and (spec.proprio_dim == 6 or (imu is not None and wheel is not None))
        proprio_mask.append(valid)
        proprio.append(build_proprioception_feature(
            odom, previous, imu_sample=imu, encoder_sample=wheel, dim=spec.proprio_dim
        )["vector"] if valid else np.zeros(spec.proprio_dim))
        previous = odom
        pointgoal.append(view.pointgoal_gps_compass or (0.0, 0.0))
        pointgoal_mask.append(view.pointgoal_status == "valid")
        if spec.tracks:
            tracks.append(view.human_tracks.tracks)
            track_masks.append(view.human_tracks.valid_mask)
        if image_process:
            sample = frame.sample("depth")
            if sample is None:
                images.append(np.zeros((image_h, image_w, 3), dtype=np.float32))
                depths.append(np.zeros((image_h, image_w), dtype=np.float32))
                masks.append(np.zeros((image_h, image_w), dtype=bool))
            else:
                shape = sample.payload.shape
                result = image_process.prepare_for_inference(
                    np.frombuffer(sample.rgb.pixels, dtype=np.uint8).reshape(*shape, 3),
                    np.asarray(sample.payload.values, dtype=np.float32).reshape(shape),
                    np.asarray(sample.payload.valid_mask, dtype=bool).reshape(shape), depth_unit_m=1.0,
                )
                images.append(result.rgb)
                depths.append(result.depth)
                masks.append(result.valid_mask)
    result = {
        "history_time_ns": times, "past_limited_commands": _history_commands(run, times),
        "proprioception": np.stack(proprio), "proprioception_valid": np.asarray(proprio_mask),
        "pointgoal_gps_compass": np.asarray(pointgoal), "pointgoal_valid": np.asarray(pointgoal_mask),
        "capture_clock": clock,
    }
    if spec.tracks:
        result.update(human_tracks=np.stack(tracks), human_tracks_valid=np.stack(track_masks))
    if image_process:
        result.update(rgb=np.stack(images), depth=np.stack(depths), visibility_mask=np.stack(masks),
                      depth_calibration=asdict(image_process.depth_calibration),
                      rgb_calibration=asdict(image_process.rgb_calibration))
    if spec.static_map:
        result["static_map"] = scene["static_map"]
    return result


def _plan_at(run, manifest, anchor_ns):
    tick = anchor_ns // manifest["native_control_dt_ns"]
    chunk = next(c for c in manifest["trace_chunks"] if c["from_tick"] <= tick <= c["to_tick"])
    reader = MPPITraceReader(run / chunk["path"])
    return reader.get_plan_bundle(tick - chunk["from_tick"])


def _human_state(actors):
    output = []
    for actor in actors:
        output.append([actor["pose"]["x"], actor["pose"]["y"],
                       actor["velocity"]["linear_x"], actor["velocity"]["linear_y"]])
    return np.asarray(output, dtype=np.float64).reshape(-1, 4)


def _observational_labels(run, manifest, anchor_ns, spec):
    future = anchor_ns + spec.grid_dt_ns * np.arange(1, spec.future_intervals + 1, dtype=np.int64)
    rows = {row["time_ns"]: row for row in iter_jsonl(run / "ground_truth.jsonl")
            if anchor_ns <= row["time_ns"] <= future[-1]}
    anchor = rows[anchor_ns]
    pose = lambda row: [row["robot"]["pose"][axis] for axis in ("x", "y", "yaw")]
    slots = manifest["human_slots"]
    ids = [actor["entity_id"] for actor in anchor["humans"]]
    n = len(ids)
    mask = np.array([int(t) in rows for t in future])
    actions = list(iter_jsonl(run / "actions.jsonl"))
    execution = [row for row in iter_jsonl(run / "ground_truth.jsonl") if "executed" in row]
    limited = np.full((spec.future_intervals, 3), np.nan)
    realized = np.full_like(limited, np.nan)
    people = np.full((spec.future_intervals, slots, 4), np.nan)
    robot = np.full((spec.future_intervals, 3), np.nan)
    anchor_people = np.full((slots, 4), np.nan)
    anchor_people[:n] = _human_state(anchor["humans"])
    actor_mask = np.arange(slots) < n
    for i, timestamp in enumerate(future):
        if timestamp in rows:
            row = rows[timestamp]
            if [actor["entity_id"] for actor in row["humans"]] != ids:
                raise ValueError("actor order changed within the archived rollout")
            people[i, :n] = _human_state(row["humans"])
            robot[i] = pose(row)
            start = timestamp - spec.grid_dt_ns
            limited[i] = _interval_command(actions, start, timestamp, "limited")
            realized[i] = _interval_command(execution, start, timestamp, "executed")
    human_mask = mask[:, None] & actor_mask[None, :]
    m1 = build_m1_human_trajectory_target(
        anchor_robot_pose_world=np.array(pose(anchor)), anchor_human_states_world=anchor_people,
        anchor_human_valid_mask=actor_mask, future_human_states_world=people,
        future_human_valid_mask=human_mask, valid_horizon_mask=mask,
        human_actor_ids=ids + [None] * (slots - n),
    )
    return {
        "timestamps_ns": future, "valid_horizon_mask": mask, "future_human_states_10hz": people,
        "future_human_valid_mask": human_mask, "future_robot_pose_10hz": robot,
        "anchor_robot_pose_world": pose(anchor), "m1_human_trajectory_target": m1,
        "applied_limited_10hz": limited, "executed_realized_10hz": realized,
    }


def _future_bev(run, future):
    scene = read_json(run / "scene.json")["collision_projection"]
    geometry = {"Circle": Circle, "Rectangle": Rectangle, "RotatedRectangle": RotatedRectangle}
    collision = WorldCollision(
        tuple(Rectangle(**row) for row in scene["floors"]),
        tuple(geometry[row["shape"]](**row["parameters"]) for row in scene["walls"]),
        tuple(scene["wall_ids"]),
    )
    cfg = load_gt_primitives_config(CONFIG_ROOT / "dataset/gt_primitives_v1.yaml")
    bev = cfg["bev"]
    settings = OmegaConf.load(run / "resolved.yaml")
    origin = Pose2D(*future["anchor_robot_pose_world"])
    valid = np.asarray(future["valid_horizon_mask"], dtype=bool)
    output = np.zeros((len(valid), 4, bev["grid_height"], bev["grid_width"]), dtype=np.uint8)
    for i, (people, present, keep) in enumerate(zip(
        future["future_human_states_10hz"], future["future_human_valid_mask"], valid, strict=True,
    )):
        if keep:
            truth = SimpleNamespace(
                robot=SimpleNamespace(pose=origin),
                humans=tuple(SimpleNamespace(pose=Pose2D(p[0], p[1], 0.0))
                             for p, exists in zip(people, present, strict=True) if exists),
            )
            output[i] = rasterize_gt_bev(
                collision, truth, human_radius_m=float(settings.scenarios.human_profile.radius_m),
                bev_config=bev, anchor_pose=origin,
            )["gt_bev_class_channels"]
    return output


def load_window(run, row, spec):
    manifest = read_json(run / "manifest.json")
    anchor = row["anchor_ns"]
    inputs = load_inputs(run, anchor, spec)
    if row["branch_file"]:
        branch_path = Path(row["branch_file"])
        if branch_path.name != row["branch_file"] or branch_path.suffix != ".json":
            raise ValueError("window index names an invalid branch path")
        result = read_json(run / "branches" / branch_path)
        branch = result["branches"][row["branch_ordinal"]]
        if branch["anchor_time_ns"] != anchor or branch["branch_family_id"] != manifest["branch_family_id"]:
            raise ValueError("branch identity differs from the window index")
        if not branch["known_before_anchor"] or branch["stress_test_safety_disabled"]:
            raise ValueError("intervention violates decision-time or shield requirements")
        future = branch["future_10hz"]
        controls = np.asarray(future["proposed_candidate_10hz"], dtype=np.float64)
        candidate_valid = np.ones(spec.future_intervals, dtype=bool)
    else:
        future = _observational_labels(run, manifest, anchor, spec)
        bundle = _plan_at(run, manifest, anchor)
        if bundle["mppi.planning_timestamp_ns"] > anchor:
            raise ValueError("observational candidate uses a future decision")
        controls = np.asarray(bundle["mppi.optimized_controls"], dtype=np.float64)
        candidate_valid = np.asarray(bundle["mppi.action_valid_mask"], dtype=bool)
    if controls.shape != (spec.future_intervals, 3) or not np.isfinite(controls).all():
        raise ValueError("invalid decision-time controls at anchor")
    inputs["candidate_controls"] = controls
    inputs["candidate_valid_mask"] = candidate_valid
    labels = {**future, "cooperation_class": manifest["cooperation_class"]}
    if spec.bev:
        labels["m2_bev_class_channels"] = _future_bev(run, future)
    return {"inputs": inputs, "labels": labels, "index": row}


def paired_training_rows(rows):
    """Pair observational windows and interventional families at a 1:1 rate."""
    natural, branches = [], {}
    for row in rows:
        if row["split"] != "train":
            continue
        if row["branch_file"]:
            branches.setdefault((row["family_id"], row["anchor_ns"], row["branch_file"]), []).append(row)
        else:
            natural.append(row)
    for observation, family in zip(natural, branches.values(), strict=False):
        yield tuple(chain((observation,), family))
