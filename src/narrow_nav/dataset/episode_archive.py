"""Stage and read one native natural episode with separate offline label channels."""

import json
from collections import Counter
from contextlib import ExitStack
from dataclasses import asdict
from functools import partial
from pathlib import Path

import numpy as np

from narrow_nav.core.types import WORLD_FRAME
from narrow_nav.simulation.depth_config import DEPTH_SENSOR_ID, RGB_FRAME_ID
from narrow_nav.simulation.record_depth import _write_boundary
from narrow_nav.simulation.rgbd_archive import DEPTH_UNIT_M, RGBD_STORAGE_FORMAT

from .raw_episode import iter_depth_sensor_stream, iter_numeric_sensor_stream

ARCHIVE_VERSION = 1
NUMERIC_STREAMS = ("lidar", "imu", "wheel_encoder", "odometry")
OBSERVATION_STREAMS = (DEPTH_SENSOR_ID, *NUMERIC_STREAMS)


def write_json(path: Path, value) -> None:
    path.write_text(json.dumps(value, sort_keys=True, allow_nan=False, separators=(",", ":")) + "\n")


def read_json(path: Path):
    return json.loads(path.read_bytes())


def iter_jsonl(path: Path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def branch_json(value):
    """Represent masked, unavailable array values by JSON null with the original masks."""
    if isinstance(value, np.ndarray):
        return branch_json(value.tolist())
    if isinstance(value, (list, tuple)):
        return [branch_json(item) for item in value]
    if isinstance(value, dict):
        return {key: branch_json(item) for key, item in value.items()}
    if isinstance(value, float) and not np.isfinite(value):
        return None
    if isinstance(value, np.generic):
        return branch_json(value.item())
    return value


class NativeArchiveWriter:
    """Reuse the legacy boundary encoder while streaming an independently staged archive."""

    def __init__(self, root: Path, engine, scene, calibration) -> None:
        self.root = root
        self.engine = engine
        self.scene = scene
        self.calibration = calibration
        self.counts: Counter[str] = Counter()
        self.stack = ExitStack()

    def __enter__(self):
        try:
            (self.root / "observations").mkdir(parents=True)
            (self.root / "ground_truth").mkdir()
            raw = {name: self._open(f"observations/{name}.jsonl") for name in NUMERIC_STREAMS}
            self.boundary = partial(
                _write_boundary, self.root, self._open("observations.jsonl"),
                self._open("ground_truth.jsonl"), self._open("actions.jsonl"), raw,
                self._open("ground_truth/capture_visibility.jsonl"), self.scene,
                self.calibration, self.engine,
            )
            self.events = self._open("events.jsonl")
            self.fingerprints = self._open("ground_truth/prefix_samples.jsonl")
            self.anchor_evidence = self._open("ground_truth/anchor_evidence.jsonl")
        except BaseException:
            self.stack.close()
            raise
        return self

    def _open(self, relative):
        return self.stack.enter_context((self.root / relative).open("x", encoding="utf-8"))

    def record(self, observation, step=None) -> None:
        self.counts.update(self.boundary(observation, step))
        if step is not None:
            for contact in step.contacts:
                self.events.write(json.dumps(asdict(contact), allow_nan=False) + "\n")

    def __exit__(self, *exc_info):
        return self.stack.__exit__(*exc_info)

    def finish(self, manifest: dict) -> None:
        metadata = self.engine.get_metadata()
        episode = metadata.episode
        if metadata.status not in ("terminated", "truncated"):
            raise ValueError("the natural episode lacks a valid terminal interval")
        if metadata.unavailable_sensors or any(not self.counts[s] for s in OBSERVATION_STREAMS):
            raise ValueError("the full native sensor profile is incomplete")
        native = asdict(metadata)
        native.pop("resolved_config")
        # Existing raw readers use these top-level fields and the paired native format.
        native.update(
            schema_version=episode.config.schema_version, episode_id=episode.episode_id,
            episode_seed=episode.config.episode_seed, run_id=episode.run_id,
            episode_ordinal=episode.episode_ordinal, scenario_id=episode.config.scenario_id,
            storage_format=RGBD_STORAGE_FORMAT, collection_archive_version=ARCHIVE_VERSION,
            step_count=metadata.last_valid_tick, depth_frame_count=self.counts["depth"],
            resolved_config_path="resolved.yaml", scene_path="scene.json",
            capture_visibility_path="ground_truth/capture_visibility.jsonl",
            capture_calibration=self.calibration.summary_dict(),
            rgbd_encoding={"compression": "npz_deflate_lossless", "geometry": "native_rectified",
                           "rgb_dtype": "uint8", "rgb_frame_id": RGB_FRAME_ID,
                           "depth_dtype": "uint16", "depth_unit_m": DEPTH_UNIT_M,
                           "invalid_depth": 0, "timestamp_clock": "simulation_time_ns"},
            **manifest,
        )
        native["raw_streams"] = {
            name: {"path": f"observations/{name}.jsonl", "sample_count": self.counts[name]}
            for name in NUMERIC_STREAMS
        }
        native["raw_streams"].update({
            name: {"path_pattern": "observations/depth_{sample_index:08d}.npz",
                   "sample_count": self.counts["depth"]} for name in ("rgb", "depth")
        })
        write_json(self.root / "scene.json", {
            "schema_version": episode.config.schema_version, "episode_id": episode.episode_id,
            "frame_id": WORLD_FRAME, "position_unit": "m",
            "robot_initial_pose": asdict(self.scene.robot.pose),
            "robot_goal": asdict(self.scene.robot.goal),
             "static_map": asdict(self.scene.collision.planar_world()),
            "collision_projection": {
                "floors": [asdict(shape) for shape in self.scene.collision.floors],
                "walls": [{"shape": type(shape).__name__, "parameters": asdict(shape)}
                          for shape in self.scene.collision.walls],
                "wall_ids": self.scene.collision.wall_ids,
            },
        })
        (self.root / "resolved.yaml").write_text(metadata.resolved_config)
        write_json(self.root / "manifest.json", native)


class EpisodeObservations:
    """Observation-only surface for the native archive or an inference loader."""

    def __init__(self, root: Path):
        self.root = root
        self.manifest = read_json(root / "manifest.json")

    def samples(self, sensor_id: str):
        if sensor_id == DEPTH_SENSOR_ID:
            return iter_depth_sensor_stream(self.root)
        if sensor_id in NUMERIC_STREAMS:
            return iter_numeric_sensor_stream(self.root, sensor_id)
        raise ValueError(f"unknown observation stream {sensor_id!r}")

    def scene(self):
        return read_json(self.root / "scene.json")
