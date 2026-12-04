"""Record native sensor streams and privileged episode context for offline training."""

from argparse import ArgumentParser
from collections import Counter
from contextlib import ExitStack
from dataclasses import asdict
from functools import partial
from json import dumps
from os import environ
from pathlib import Path
from platform import platform
from tempfile import TemporaryDirectory
from typing import TextIO

import numpy as np
from omegaconf import DictConfig, OmegaConf

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.observations import Observation, SensorPayload
from narrow_nav.core.protocols import SimulationStepResult
from narrow_nav.core.types import WORLD_FRAME, Twist2D
from narrow_nav.dataset.visibility_qa import (
    compute_calibrated_gt_visibility,
    compute_rgb_gt_visibility,
)
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.perception.calibration import (
    SensorCalibrationBundle,
    build_mecanum_calibration,
)

from .configuration import (
    SceneGeometry,
    compose_config,
    mecanum_sensor_heights,
    prediction_horizon_from_config,
)
from .depth_config import DEPTH_SENSOR_ID, RGB_FRAME_ID, depth_from_config
from .depth_report import write_depth_report
from .lidar_config import LIDAR_SENSOR_ID
from .mujoco_engine import MuJoCoEngine
from .rgbd_archive import DEPTH_UNIT_M, RGBD_STORAGE_FORMAT, encode_depth_mm

_STOP = Twist2D(0, 0, 0)


def _write_depth(path: Path, payload: SensorPayload, **metadata: object) -> None:
    depth_mm, valid = encode_depth_mm(
        np.asarray(payload.values, dtype=np.float32).reshape(payload.shape),
        np.asarray(payload.valid_mask, dtype=np.bool_).reshape(payload.shape),
    )
    np.savez_compressed(
        path,
        depth_mm=depth_mm,
        depth_unit_m=DEPTH_UNIT_M,
        valid_mask=valid,
        **metadata,
    )


def _write_capture_visibility(
    output: TextIO,
    engine: MuJoCoEngine,
    scene: SceneGeometry,
    calibration: SensorCalibrationBundle,
    header: dict,
) -> None:
    depth_by_time = {frame.capture_time_ns: frame for frame in engine.get_clean_depth()}
    lidar_by_time = {scan.capture_time_ns: scan for scan in engine.get_clean_lidar()}
    rgb = engine.get_metadata().depth_stream.profile.rgb
    actor_radius = max((human.radius_m for human in scene.humans), default=0.25)
    for truth in engine.get_capture_ground_truth():
        physics_stamp = truth.stamp.timestamp
        time_ns = physics_stamp.time_ns
        depth = depth_by_time.get(time_ns)
        lidar = lidar_by_time.get(time_ns)
        visibility = compute_calibrated_gt_visibility(
            scene.collision,
            truth,
            calibration,
            n_max=len(truth.humans),
            human_radius_m=actor_radius,
            clean_depth=depth,
            clean_lidar=lidar,
        )
        sources = {}
        for sensor_id, frame in ((DEPTH_SENSOR_ID, depth), (LIDAR_SENSOR_ID, lidar)):
            if frame is not None:
                sources[sensor_id] = {
                    "sample_index": frame.sample_index,
                    "frame_id": frame.frame_id,
                    "visible": visibility[f"{sensor_id}_visibility_mask"].tolist(),
                    "reasons": visibility[f"{sensor_id}_reasons"],
                }
        if depth is not None:
            reasons = compute_rgb_gt_visibility(
                scene.collision, truth, calibration, rgb, human_radius_m=actor_radius
            )
            sources["rgb"] = {
                "sample_index": depth.sample_index,
                "frame_id": RGB_FRAME_ID,
                "visible": [reason == "visible" for reason in reasons],
                "reasons": reasons,
            }
        output.write(
            dumps(
                {
                    **header,
                    "capture_time_ns": time_ns,
                    "physics_tick": physics_stamp.tick,
                    "human_ids": [human.entity_id for human in truth.humans],
                    "robot": truth.robot.to_dict(),
                    "humans": [human.to_dict() for human in truth.humans],
                    "sensor_visibility": sources,
                },
                allow_nan=False,
            )
            + "\n"
        )


def _write_boundary(
    run: Path,
    observations: TextIO,
    ground_truth: TextIO,
    actions: TextIO,
    raw_streams: dict[str, TextIO],
    capture_visibility: TextIO,
    scene: SceneGeometry,
    calibration: SensorCalibrationBundle,
    engine: MuJoCoEngine,
    observation: Observation,
    step: SimulationStepResult | None = None,
) -> Counter[str]:
    stamp = observation.stamp
    header = {
        "schema_version": stamp.schema_version,
        "episode_id": stamp.episode_id,
    }
    captured: dict[str, list[int]] = {}
    for sample in engine.get_captured_samples():
        captured.setdefault(sample.sensor_id, []).append(sample.sample_index)
        if sample.sensor_id != DEPTH_SENSOR_ID:
            raw_streams[sample.sensor_id].write(
                dumps({**header, **asdict(sample)}, allow_nan=False) + "\n"
            )
            continue
        if sample.payload is None or sample.rgb is None:
            raise ValueError(
                "record_depth requires both images for every RGB-D capture"
            )
        name = f"depth_{sample.sample_index:08d}.npz"
        _write_depth(
            run / "observations" / name,
            sample.payload,
            **header,
            sensor_id=sample.sensor_id,
            source=sample.source,
            frame_id=sample.frame_id,
            sample_index=sample.sample_index,
            capture_time_ns=sample.capture_time_ns,
            available_time_ns=sample.available_time_ns,
            rgb=np.frombuffer(sample.rgb.pixels, dtype=np.uint8).reshape(
                sample.rgb.height, sample.rgb.width, 3
            ),
            rgb_frame_id=RGB_FRAME_ID,
        )
    published = (
        (slot.sample for slot in observation.sensors if slot.sample is not None)
        if step is None
        else iter(step.sensor_samples)
    )
    published_indices: dict[str, list[int]] = {}
    for sample in published:
        published_indices.setdefault(sample.sensor_id, []).append(sample.sample_index)
    clean_indices = []
    for clean in engine.get_clean_depth():
        _write_depth(
            run / "ground_truth" / f"depth_{clean.sample_index:08d}.npz",
            clean.payload,
            **header,
            frame_id=clean.frame_id,
            sample_index=clean.sample_index,
            capture_time_ns=clean.capture_time_ns,
        )
        clean_indices.append(clean.sample_index)
    tick = stamp.timestamp.tick
    boundary = {
        **header,
        "tick": tick,
        "time_ns": stamp.timestamp.time_ns,
        "record": "reset" if step is None else "step",
    }
    observations.write(
        dumps(
            {
                **boundary,
                "sensors": [
                    {
                        "sensor_id": slot.sensor_id,
                        "status": slot.status,
                        "reason": slot.reason,
                        "sample_index": slot.sample.sample_index
                        if slot.sample
                        else None,
                    }
                    for slot in observation.sensors
                ],
                "new_depth_indices": published_indices.get(DEPTH_SENSOR_ID, []),
                "captured_depth_indices": captured.get(DEPTH_SENSOR_ID, []),
                "new_sample_indices": published_indices,
                "captured_sample_indices": captured,
            }
        )
        + "\n"
    )
    truth = engine.get_ground_truth()
    privileged = {
        **boundary,
        "robot": truth.robot.to_dict(),
        "humans": [human.to_dict() for human in truth.humans],
        "clean_depth_indices": clean_indices,
    }
    if step is not None:
        interval = {
            **boundary,
            "step_index": tick - 1,
            "start_time_ns": step.requested.stamp.timestamp.time_ns,
            "end_time_ns": stamp.timestamp.time_ns,
        }
        actions.write(
            dumps(
                {
                    **interval,
                    "requested": asdict(step.requested),
                    "limited": asdict(step.limited),
                }
            )
            + "\n"
        )
        privileged.update(
            **interval,
            executed=asdict(step.executed),
            contacts=[asdict(contact) for contact in step.contacts],
            terminated=step.terminated,
            truncated=step.truncated,
            end_reason=step.end_reason,
        )
    ground_truth.write(dumps(privileged) + "\n")
    _write_capture_visibility(capture_visibility, engine, scene, calibration, header)
    return Counter({sensor_id: len(indices) for sensor_id, indices in captured.items()})


def record_depth_episode(
    config: DictConfig,
    output_root: Path,
    command: Twist2D = _STOP,
    *,
    report: bool = False,
    active_humans: bool = False,
) -> Path:
    """Record all configured sources and publish the episode atomically."""
    if depth_from_config(config) is None:
        raise ValueError("record_depth requires a D435i depth profile")
    output_root.mkdir(parents=True, exist_ok=True)
    backend = create_human_backend(config.humans.backend) if active_humans else None
    engine = MuJoCoEngine(human_backend=backend, capture_truth=True)
    try:
        engine.load(config)
        scene = engine.get_archive_scene()
        # The parent run appears only after every channel and manifest is complete.
        with TemporaryDirectory(prefix=".depth-", dir=output_root) as staging:
            run = Path(staging)
            (run / "observations").mkdir()
            (run / "ground_truth").mkdir()
            counts: Counter[str] = Counter()
            raw_streams: dict[str, TextIO] = {}
            calibration = None
            runtime_failure = None
            with (
                ExitStack() as stack,
                (run / "observations.jsonl").open("w") as observations,
                (run / "ground_truth.jsonl").open("w") as ground_truth,
                (run / "actions.jsonl").open("w") as actions,
                (run / "ground_truth/capture_visibility.jsonl").open("w") as visibility,
            ):
                # Catch only runtime failures here. An I/O failure leaves staging unpublished.
                try:
                    observation = engine.reset()
                except Exception as exc:
                    if engine.get_metadata().status != "failed":
                        raise
                    runtime_failure = exc
                if runtime_failure is None:
                    streams = engine.get_metadata()
                    raw_streams = {
                        stream.sensor_id: stack.enter_context(
                            (run / "observations" / f"{stream.sensor_id}.jsonl").open(
                                "w"
                            )
                        )
                        for stream in (
                            streams.lidar_stream,
                            streams.imu_stream,
                            streams.wheel_encoder_stream,
                            streams.odometry_stream,
                        )
                        if stream is not None
                    }
                    lidar_height, depth_height = mecanum_sensor_heights(config)
                    calibration = build_mecanum_calibration(
                        depth_config=streams.depth_stream.profile,
                        lidar_config=streams.lidar_stream.profile
                        if streams.lidar_stream
                        else None,
                        lidar_height_m=lidar_height,
                        depth_camera_height_m=depth_height,
                    )
                    write_boundary = partial(
                        _write_boundary,
                        run,
                        observations,
                        ground_truth,
                        actions,
                        raw_streams,
                        visibility,
                        scene,
                        calibration,
                        engine,
                    )
                    counts.update(write_boundary(observation))
                    while engine.get_metadata().status == "running":
                        robot = engine.get_ground_truth().robot
                        try:
                            result = engine.step(
                                RobotAction(robot.entity_id, command, robot.timestamp)
                            )
                        except Exception as exc:
                            if engine.get_metadata().status != "failed":
                                raise
                            runtime_failure = exc
                            break
                        counts.update(write_boundary(result.observation, result))

            metadata = engine.get_metadata()
            episode = metadata.episode
            count = counts[DEPTH_SENSOR_ID]
            scene_path = "scene.json"
            (run / scene_path).write_text(
                dumps(
                    {
                        "schema_version": episode.config.schema_version,
                        "episode_id": episode.episode_id,
                        "frame_id": WORLD_FRAME,
                        "position_unit": "m",
                        "robot_initial_pose": asdict(scene.robot.pose),
                        "robot_goal": asdict(scene.robot.goal),
                        "static_map": asdict(scene.collision.planar_world()),
                    },
                    indent=2,
                    allow_nan=False,
                )
                + "\n"
            )
            horizon_steps, horizon_dt_ns = prediction_horizon_from_config(
                config, episode.config
            )
            manifest = asdict(metadata)
            manifest.pop("resolved_config")
            manifest.update(
                schema_version=episode.config.schema_version,
                episode_id=episode.episode_id,
                episode_ordinal=episode.episode_ordinal,
                run_id=episode.run_id,
                episode_seed=episode.config.episode_seed,
                scenario_id=episode.config.scenario_id,
                resolved_config_path="resolved.yaml",
                prediction_horizon={
                    "horizon_steps": horizon_steps,
                    "dt_ns": horizon_dt_ns,
                    "dt_s": horizon_dt_ns / 1_000_000_000,
                    "duration_s": (horizon_steps * horizon_dt_ns) / 1_000_000_000,
                },
                storage_format=RGBD_STORAGE_FORMAT,
                raw_episode_schema_version=1,
                scene_path=scene_path,
                capture_visibility_path="ground_truth/capture_visibility.jsonl",
                capture_visibility_method="calibrated_actor_probes_v1",
                rgbd_encoding={
                    "compression": "npz_deflate_lossless",
                    "geometry": "native_rectified",
                    "rgb_dtype": "uint8",
                    "depth_key": "depth_mm",
                    "depth_dtype": "uint16",
                    "depth_unit_m": DEPTH_UNIT_M,
                    "invalid_depth": 0,
                    "timestamp_clock": "simulation_time_ns",
                },
                step_count=metadata.last_valid_tick or 0,
                depth_frame_count=count,
                policy={"id": "constant_twist", "command": asdict(command)},
                platform=platform(),
                numpy_version=np.__version__,
                mujoco_gl=environ.get("MUJOCO_GL", "platform_default"),
            )
            actor_profiles = OmegaConf.select(config, "humans.cooperation.actors")
            if active_humans and actor_profiles is not None:
                path = "ground_truth/actor_profiles.json"
                (run / path).write_text(
                    dumps(
                        {
                            "schema_version": episode.config.schema_version,
                            "episode_id": episode.episode_id,
                            "actor_profiles": OmegaConf.to_container(
                                actor_profiles, resolve=True
                            ),
                        },
                        indent=2,
                        allow_nan=False,
                    )
                    + "\n"
                )
                manifest["actor_profiles_path"] = path
            manifest["raw_streams"] = {
                "rgb": {
                    "path_pattern": "observations/depth_{sample_index:08d}.npz",
                    "sample_count": count,
                },
                "depth": {
                    "path_pattern": "observations/depth_{sample_index:08d}.npz",
                    "sample_count": count,
                },
            }
            for sensor_id in raw_streams:
                manifest["raw_streams"][sensor_id] = {
                    "path": f"observations/{sensor_id}.jsonl",
                    "sample_count": counts[sensor_id],
                    "actor_visibility": "per_capture"
                    if sensor_id == LIDAR_SENSOR_ID
                    else "not_applicable",
                }
            if calibration is not None:
                manifest["capture_calibration"] = calibration.summary_dict()
            manifest["rgb_stream"] = {
                "frame_id": RGB_FRAME_ID,
                "encoding": "rgb8",
                "storage_key": "rgb",
                "pairing": "same_sample_index_capture_and_availability_as_depth",
            }
            (run / "resolved.yaml").write_bytes(metadata.resolved_config.encode())
            (run / "manifest.json").write_text(dumps(manifest, indent=2) + "\n")
            if report and count:
                write_depth_report(
                    run, count, metadata.depth_stream.profile.noise.max_depth_m
                )
            destination = output_root / episode.run_id
            run.rename(destination)
        if runtime_failure is not None:
            raise RuntimeError(
                f"capture failed; valid prefix recorded at {destination}"
            ) from runtime_failure
        return destination
    finally:
        engine.close()


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--config-dir", type=Path, default=Path("configs"))
    parser.add_argument("--output-root", type=Path, default=Path("runs"))
    parser.add_argument(
        "--report", action="store_true", help="write privileged diagnostic SVG"
    )
    parser.add_argument("--vx", type=float, default=0.0)
    parser.add_argument("--vy", type=float, default=0.0)
    parser.add_argument("--wz", type=float, default=0.0)
    parser.add_argument(
        "--active-humans", action="store_true", help="run the configured human backend"
    )
    parser.add_argument("overrides", nargs="*")
    args = parser.parse_args()
    config = compose_config(args.config_dir, args.overrides)
    if config.get("sensors") is None:
        parser.error("set sensors=d435i_vga robots=mecanum_robot")
    command = Twist2D(args.vx, args.vy, args.wz)
    print(
        record_depth_episode(
            config,
            args.output_root,
            command,
            report=args.report,
            active_humans=args.active_humans,
        )
    )


if __name__ == "__main__":
    main()
