from dataclasses import replace
from hashlib import sha256
from json import loads
from math import cos, radians, sin
from pathlib import Path
from xml.etree import ElementTree
from zipfile import ZIP_DEFLATED, ZipFile

import mujoco
import numpy as np
import pytest

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.seed import derive_seed
from narrow_nav.core.types import Twist2D
from narrow_nav.dataset.proprioception import build_proprioception_feature
from narrow_nav.dataset.raw_episode import (
    iter_depth_sensor_stream,
    iter_numeric_sensor_stream,
)
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.perception.calibration import build_mecanum_calibration
from narrow_nav.perception.policy_view import assert_policy_view_clean
from narrow_nav.perception.synchronizer import CausalSensorSynchronizer, SensorSyncSpec
from narrow_nav.simulation.configuration import compose_config
from narrow_nav.simulation.d435i_noise import D435iNoiseModel
from narrow_nav.simulation.depth_config import depth_from_config
from narrow_nav.simulation.mujoco_engine import MuJoCoEngine
from narrow_nav.simulation.record_depth import record_depth_episode
from narrow_nav.simulation.rgbd_archive import read_recorded_rgbd
from narrow_nav.simulation.world_builder import build_world

_SCENE = (
    "robots=mecanum_robot",
    "sensors=d435i",
    "worlds=corridor_120",
    "scenarios=corridor_120",
    "simulation.human_visuals=proxy",
    "experiments.duration_ns=100000000",
)


@pytest.fixture
def egl(monkeypatch):
    module = pytest.importorskip("mujoco.egl", exc_type=ImportError)
    try:
        context = module.GLContext(16, 16)
        context.make_current()
        context.free()
    except (ImportError, RuntimeError) as exc:
        pytest.skip(f"headless MuJoCo EGL context unavailable: {exc}")
    monkeypatch.setattr(mujoco, "GLContext", module.GLContext)
    monkeypatch.setenv("MUJOCO_GL", "egl")


@pytest.mark.parametrize("sensors", ["d435i", "d435i_vga"])
def test_calibration_matches_the_rendered_optical_projection(sensors):
    config = compose_config(overrides=(*_SCENE, f"sensors={sensors}"))
    world = build_world(config)
    calibration = world.depth_camera.calibration
    model = mujoco.MjModel.from_xml_string(world.mjcf)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
    camera.fixedcamid = model.camera("robot/depth_camera").id
    frustum = mujoco.mjv_camera2GLCamera(model, data, camera)
    near = frustum.frustum_near
    fx = near * calibration.width / (2 * frustum.frustum_width)
    fy = near * calibration.height / (frustum.frustum_top - frustum.frustum_bottom)
    cx = (calibration.width - 1) / 2 - frustum.frustum_center * fx / near
    cy = frustum.frustum_top * fy / near - 0.5
    assert (fx, fy, cx, cy) == pytest.approx(
        (calibration.fx_px, calibration.fy_px, calibration.cx_px, calibration.cy_px),
        abs=1e-4,
    )
    assert model.cam_ipd[camera.fixedcamid] == pytest.approx(calibration.baseline_m)
    camera_rotation = data.cam_xmat[camera.fixedcamid].reshape(3, 3)
    base = model.site("robot/base_footprint").id
    base_rotation = data.site_xmat[base].reshape(3, 3)
    optical_to_base = base_rotation.T @ camera_rotation @ np.diag((1, -1, -1))
    bundle = build_mecanum_calibration(depth_config=world.depth_camera)
    np.testing.assert_allclose(
        optical_to_base, bundle.base_to_depth_optical.rotation_matrix, atol=1e-9
    )
    pitch = radians(5.0)
    np.testing.assert_allclose(
        optical_to_base[:, 2], (cos(pitch), 0, sin(pitch)), atol=1e-9
    )
    np.testing.assert_allclose(
        base_rotation.T @ (data.cam_xpos[camera.fixedcamid] - data.site_xpos[base]),
        bundle.base_to_depth_optical.translation_m,
        atol=1e-9,
    )
    if world.depth_camera.rgb is not None:
        rgb_id = model.camera("robot/rgb_camera").id
        rgb_cal = world.depth_camera.rgb
        np.testing.assert_array_equal(model.cam_resolution[rgb_id], [640, 480])
        camera.fixedcamid = rgb_id
        rgb_frustum = mujoco.mjv_camera2GLCamera(model, data, camera)
        fx = rgb_frustum.frustum_near * 640 / (2 * rgb_frustum.frustum_width)
        fy = (
            rgb_frustum.frustum_near
            * 480
            / (rgb_frustum.frustum_top - rgb_frustum.frustum_bottom)
        )
        cx = 319.5 - rgb_frustum.frustum_center * fx / rgb_frustum.frustum_near
        cy = rgb_frustum.frustum_top * fy / rgb_frustum.frustum_near - 0.5
        assert (fx, fy, cx, cy) == pytest.approx(
            (rgb_cal.fx_px, rgb_cal.fy_px, rgb_cal.cx_px, rgb_cal.cy_px), abs=1e-4
        )
        depth_to_world = camera_rotation @ np.diag((1, -1, -1))
        rgb_to_world = data.cam_xmat[rgb_id].reshape(3, 3) @ np.diag((1, -1, -1))
        np.testing.assert_allclose(
            depth_to_world.T @ rgb_to_world, rgb_cal.rotation_to_depth, atol=2e-6
        )
        depth_id = model.camera("robot/depth_camera").id
        np.testing.assert_allclose(
            depth_to_world.T @ (data.cam_xpos[rgb_id] - data.cam_xpos[depth_id]),
            rgb_cal.translation_to_depth_m,
            atol=1e-9,
        )


@pytest.mark.parametrize("fps", [6, 15, 30, 60, 90])
def test_vga_frame_schedule_has_no_drift(fps):
    config = compose_config(
        overrides=(*_SCENE, "sensors=d435i_vga", f"sensors.capture_fps={fps}")
    )
    profile = depth_from_config(config)
    dt_ns = config.simulation.physics_dt_ns
    assert profile.captures_through(1_000_000_000) == fps + 1
    assert profile.capture_time_ns(fps, dt_ns) == 1_000_000_000
    for index in range(1, fps + 1):
        boundary_ns = profile.capture_time_ns(index, dt_ns)
        assert profile.captures_through(boundary_ns - dt_ns) == index
        assert profile.captures_through(boundary_ns) == index + 1


@pytest.mark.parametrize("sensors", ["d435i_vga", "full_p22_vga"])
def test_vga_recorder_keeps_delayed_samples_at_native_resolution(
    egl, tmp_path, sensors
):
    config = compose_config(
        overrides=(
            *_SCENE,
            f"sensors={sensors}",
            "simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]",
        )
    )
    run = record_depth_episode(config, tmp_path)
    manifest = loads((run / "manifest.json").read_text())
    stream = manifest["depth_stream"]
    assert stream["profile"]["capture_fps"] == 30
    assert stream["translation_in_base_m"] == [0.0, 0.0, 0.50]
    assert stream["rotation_optical_to_base"][2][2] == pytest.approx(sin(radians(5.0)))
    assert manifest["rgb_stream"]["encoding"] == "rgb8"
    assert (
        manifest["rgb_stream"]["pairing"]
        == "same_sample_index_capture_and_availability_as_depth"
    )
    assert manifest["depth_frame_count"] == 4
    assert manifest["storage_format"] == "narrow_nav_rgbd_npz_v2"
    assert manifest["rgbd_encoding"]["depth_unit_m"] == 0.001
    assert stream["profile"]["calibration"]["width"] == 640
    assert stream["profile"]["rgb"]["translation_to_depth_m"]
    assert stream["profile"]["rgb"]["rotation_to_depth"]
    boundaries = [
        loads(line) for line in (run / "observations.jsonl").read_text().splitlines()
    ]
    assert [entry["captured_depth_indices"] for entry in boundaries] == [
        [0],
        [1],
        [2, 3],
    ]
    assert [entry["new_depth_indices"] for entry in boundaries] == [[], [0], [1]]
    for index, capture_ns in enumerate((0, 34_000_000, 68_000_000, 100_000_000)):
        name = f"depth_{index:08d}.npz"
        with ZipFile(run / "observations" / name) as archive:
            assert all(
                item.compress_type == ZIP_DEFLATED for item in archive.infolist()
            )
        with (
            np.load(run / "observations" / name, allow_pickle=False) as measured,
            np.load(run / "ground_truth" / name, allow_pickle=False) as clean,
        ):
            assert measured["depth_mm"].shape == clean["depth_mm"].shape == (480, 640)
            assert measured["depth_mm"].dtype == clean["depth_mm"].dtype == np.uint16
            assert measured["depth_unit_m"].item() == 0.001
            assert measured["valid_mask"].shape == (480, 640)
            assert measured["source"].item() == "d435i_ideal"
            in_range = measured["valid_mask"]
            assert np.any(in_range)
            assert np.all(clean["valid_mask"][in_range])
            np.testing.assert_array_equal(
                measured["depth_mm"], np.where(in_range, clean["depth_mm"], 0)
            )
            assert measured["rgb"].shape == (480, 640, 3)
            assert measured["rgb"].dtype == np.uint8
            assert measured["rgb_frame_id"].item() == "rgb_optical"
            assert np.ptp(measured["rgb"]) > 0
            assert "rgb" not in clean.files
            assert (
                measured["capture_time_ns"].item()
                == clean["capture_time_ns"].item()
                == capture_ns
            )
            assert measured["available_time_ns"].item() == capture_ns + 40_000_000
    assert len(list((run / "observations").glob("*.npz"))) == 4
    frame = read_recorded_rgbd(run / "observations/depth_00000000.npz")
    assert frame.rgb.shape == (480, 640, 3)
    assert frame.depth_m.shape == frame.valid_mask.shape == (480, 640)


def test_sensor_profile_rejects_invalid_configuration():
    with pytest.raises(ConfigurationError, match="requires robots=mecanum_robot"):
        compose_config(overrides=("sensors=d435i",))
    with pytest.raises(ConfigurationError, match="temporal_correlation"):
        compose_config(overrides=(*_SCENE, "sensors.noise.temporal_correlation=1"))
    with pytest.raises(ConfigurationError, match="divisible by physics_dt_ns"):
        compose_config(overrides=(*_SCENE, "simulation.observation_dt_ns=33000000"))
    with pytest.raises(
        ConfigurationError, match="D435i capture requires noise.enabled=false"
    ):
        compose_config(overrides=(*_SCENE, "sensors.noise.enabled=true"))
    with pytest.raises(
        ConfigurationError, match="D435i capture requires noise.enabled=false"
    ):
        compose_config(
            overrides=(
                *_SCENE,
                "sensors=full_p22_vga",
                "sensors.depth.noise.enabled=true",
            )
        )


def test_complete_episode_keeps_raw_streams_and_separate_capture_visibility(
    egl, tmp_path
):
    config = compose_config(
        overrides=(
            *_SCENE,
            "sensors=full_p22_vga",
            "simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]",
            "sensors.imu.latency_ns=20000000",
            "scenarios.humans.0.initial_pose=[-5.4,0.0,3.14159]",
        )
    )
    run = record_depth_episode(config, tmp_path, Twist2D(0.1, 0, 0), active_humans=True)
    manifest = loads((run / "manifest.json").read_text())
    assert set(manifest["raw_streams"]) == {
        "rgb",
        "depth",
        "lidar",
        "imu",
        "wheel_encoder",
        "odometry",
    }
    assert manifest["human_motion_mode"] == "kinematic"
    sync = CausalSensorSynchronizer(
        [SensorSyncSpec(name) for name in manifest["raw_streams"] if name != "rgb"]
    )
    sync.ingest_samples(iter_depth_sensor_stream(run))
    for name, expected_count, width in (
        ("lidar", 2, 500),
        ("imu", 11, 6),
        ("wheel_encoder", 11, 4),
        ("odometry", 11, 24),
    ):
        samples = list(iter_numeric_sensor_stream(run, name))
        assert len(samples) == expected_count
        assert samples[0].capture_time_ns == 0
        assert samples[-1].capture_time_ns == 100_000_000
        assert all(sample.payload.shape == (width,) for sample in samples)
        sync.ingest_samples(samples)
    last_imu = list(iter_numeric_sensor_stream(run, "imu"))[-1]
    assert last_imu.available_time_ns == 120_000_000
    boundaries = [
        loads(line) for line in (run / "observations.jsonl").read_text().splitlines()
    ]
    assert 10 in boundaries[-1]["captured_sample_indices"]["imu"]
    assert 10 not in boundaries[-1]["new_sample_indices"]["imu"]
    assert "sensor_visibility" not in boundaries[-1]
    frame = sync.query(100_000_000)
    assert frame.sample("depth").sample_index == 1
    assert frame.sample("imu").sample_index == 8
    assert build_proprioception_feature(frame.sample("odometry"), dim=6)[
        "vector"
    ].shape == (6,)
    feature = build_proprioception_feature(
        frame.sample("odometry"),
        imu_sample=frame.sample("imu"),
        encoder_sample=frame.sample("wheel_encoder"),
        dim=16,
    )
    assert feature["vector"].shape == (16,)

    context = loads((run / manifest["scene_path"]).read_text())
    assert context["robot_goal"] == {"x": 13.0, "y": 0.0, "frame_id": "world"}
    assert context["static_map"]["floors"] and context["static_map"]["solids"]
    captures = [
        loads(line)
        for line in (run / manifest["capture_visibility_path"]).read_text().splitlines()
    ]
    assert [row["capture_time_ns"] for row in captures] == [
        0,
        34_000_000,
        68_000_000,
        100_000_000,
    ]
    assert captures[1]["robot"]["timestamp"]["time_ns"] == 34_000_000
    with pytest.raises(ContractError, match="sensor_visibility"):
        assert_policy_view_clean(captures[1])
    assert captures[1]["human_ids"] == ["human_01"]
    assert set(captures[1]["sensor_visibility"]) == {"rgb", "depth"}
    assert captures[0]["sensor_visibility"]["rgb"]["visible"] == [True]
    assert captures[0]["sensor_visibility"]["depth"]["visible"] == [False]
    assert captures[0]["sensor_visibility"]["lidar"]["visible"] == [True]
    assert captures[-1]["sensor_visibility"]["lidar"]["sample_index"] == 1
    assert len((run / "ground_truth.jsonl").read_text().splitlines()) == 3
    assert len((run / "actions.jsonl").read_text().splitlines()) == 2


def test_disparity_noise_grows_with_range_and_keeps_invalid_pixels():
    profile = depth_from_config(compose_config(overrides=_SCENE))
    cfg = replace(
        profile.noise, enabled=True, hole_probability=0.0, temporal_sigma_px=0.0
    )
    model = D435iNoiseModel(profile.calibration, cfg)
    shape = (profile.calibration.height, profile.calibration.width)
    rng_seed = 11
    rms = []
    for distance in (1.0, 4.0):
        clean = np.full(shape, distance, dtype=np.float32)
        clean[0, 0:3] = (0, np.nan, cfg.max_depth_m + 1)
        model.reset(rng_seed)
        source = clean.copy()
        noisy, mask = model.apply(clean)
        np.testing.assert_array_equal(clean, source)
        assert not mask[0, :3].any()
        assert (noisy[~mask] == 0).all()
        # The finite right imager loses a disparity-wide strip on the left.
        assert not mask[:, 0].any()
        rms.append(np.sqrt(np.mean((noisy[mask] - distance) ** 2)))
    assert rms[1] > 10 * rms[0]

    clean = np.full(shape, 2.0, dtype=np.float32)
    clean[0, 0] = 0
    ideal = D435iNoiseModel(profile.calibration, replace(cfg, enabled=False))
    measured, mask = ideal.apply(clean)
    np.testing.assert_array_equal(measured, clean)
    np.testing.assert_array_equal(mask, clean > 0)


def test_runtime_replays_seeds_and_keeps_samples_on_the_physics_grid(egl):
    engine = MuJoCoEngine()
    try:
        engine.load(
            compose_config(overrides=(*_SCENE, "simulation.observation_dt_ns=20000000"))
        )

        def capture(seed):
            observation = engine.reset(seed=seed)
            sample = next(
                slot.sample for slot in observation.sensors if slot.sensor_id == "depth"
            )
            assert sample.source == "d435i_ideal"
            assert sample.payload is not engine.get_clean_depth()[0].payload
            samples, truth = [sample], [engine.get_clean_depth()[0]]
            while engine.get_metadata().status == "running":
                result = engine.stop()
                samples.extend(result.sensor_samples)
                truth.extend(engine.get_clean_depth())
                assert (
                    next(
                        slot.sample
                        for slot in result.observation.sensors
                        if slot.sensor_id == "depth"
                    )
                    is samples[-1]
                )
            return samples, truth

        first, clean = capture(42)
        replay, replay_clean = capture(42)
        alternate, alternate_clean = capture(43)
        assert first == replay
        assert clean == replay_clean == alternate_clean
        assert first == alternate
        assert [frame.capture_time_ns for frame in first] == list(
            range(0, 100000001, 20000000)
        )
        assert [frame.available_time_ns for frame in first] == [
            frame.capture_time_ns for frame in first
        ]

        engine.load(
            compose_config(overrides=(*_SCENE, "simulation.observation_dt_ns=80000000"))
        )
        reset = engine.reset()
        step = engine.stop()
        assert step.observation.sensors == reset.sensors
        assert step.sensor_samples == () and engine.get_clean_depth() == ()
        assert engine.stop().sensor_samples[0].capture_time_ns == 80000000
    finally:
        engine.close()


def test_robot_human_and_depth_share_one_runtime_and_replay(egl):
    config = compose_config(
        overrides=(
            "robots=mecanum_robot",
            "sensors=d435i",
            "humans=scripted",
            "scenarios.humans.0.initial_pose=[0,-0.2,-3.141592653589793]",
            "scenarios.humans.0.goal=[-2,-0.2]",
            "simulation.observation_dt_ns=20000000",
            "experiments.duration_ns=200000000",
        )
    )
    engine = MuJoCoEngine(human_backend=create_human_backend(config.humans.backend))
    try:
        engine.load(config)
        replays = []
        for _ in range(2):
            observation = engine.reset(seed=71)
            start = engine.get_ground_truth()
            metadata = engine.get_metadata()
            stream = metadata.depth_stream
            assert metadata.human_backend_id == "scripted"
            assert metadata.human_backend_seed == derive_seed(71, "human_backend")
            assert stream.seed is None and stream.rng is None
            assert "depth" not in metadata.unavailable_sensors
            assert observation.stamp == start.stamp
            (depth_slot,) = (
                slot for slot in observation.sensors if slot.sensor_id == "depth"
            )
            assert depth_slot.status == "valid"
            samples, clean_frames = [depth_slot.sample], list(engine.get_clean_depth())
            poses = []

            for tick in range(4):
                step = engine.step(
                    RobotAction(
                        start.robot.entity_id, Twist2D(0.3, 0, 0), start.robot.timestamp
                    )
                )
                end = step.ground_truth
                (motion,) = step.human_motion_results
                assert motion.requested.entity_id == start.humans[0].entity_id
                assert motion.requested.timestamp == start.stamp.timestamp
                assert start.stamp.timestamp.time_ns == tick * 50_000_000
                assert step.observation.stamp == end.stamp
                assert end.stamp.timestamp.time_ns == (tick + 1) * 50_000_000
                assert (
                    motion.requested.velocity.linear_x
                    < motion.limited.velocity.linear_x
                    < 0
                )
                assert motion.executed.velocity.linear_x == pytest.approx(
                    motion.limited.velocity.linear_x, abs=1e-9
                )
                assert end.humans[0].pose.x - start.humans[0].pose.x == pytest.approx(
                    motion.limited.velocity.linear_x * 0.05, abs=1e-9
                )
                assert step.human_motion_blocked_substeps == 0
                assert step.clearance.human_wall_m > 0
                assert step.contacts == ()
                (depth_slot,) = (
                    slot
                    for slot in step.observation.sensors
                    if slot.sensor_id == "depth"
                )
                assert depth_slot.sample is step.sensor_samples[-1]
                samples.extend(step.sensor_samples)
                clean_frames.extend(engine.get_clean_depth())
                poses.append((end.robot.pose, end.humans[0].pose))
                start = end

            assert start.robot.pose.x > -3.0
            assert [sample.capture_time_ns for sample in samples] == list(
                range(0, 200_000_001, 20_000_000)
            )
            shape = (
                stream.profile.calibration.height,
                stream.profile.calibration.width,
            )
            for sample, clean in zip(samples, clean_frames, strict=True):
                assert sample.sample_index == clean.sample_index
                assert (
                    sample.capture_time_ns
                    == clean.capture_time_ns
                    == sample.available_time_ns
                )
                assert sample.frame_id == clean.frame_id == stream.frame_id
                assert sample.source == "d435i_ideal"
                assert sample.payload.shape == clean.payload.shape == shape
                assert any(sample.payload.valid_mask) and any(clean.payload.valid_mask)
                for value, valid, reference in zip(
                    sample.payload.values,
                    sample.payload.valid_mask,
                    clean.payload.values,
                    strict=True,
                ):
                    assert value == (reference if valid else 0.0)
            assert engine.get_metadata().status == "truncated"
            replays.append((poses, samples, clean_frames))
        assert replays[0] == replays[1]
    finally:
        engine.close()


def test_recorded_dataset_separates_clean_depth_and_matches_policy_input(
    egl, tmp_path: Path
):
    config = compose_config(
        overrides=(*_SCENE, "simulation.observation_dt_ns=20000000")
    )
    run = record_depth_episode(config, tmp_path, report=True)
    manifest = loads((run / "manifest.json").read_text())
    assert manifest["status"] == "truncated"
    assert manifest["depth_frame_count"] == 6
    assert (
        manifest["episode"]["config_sha256"]
        == sha256((run / "resolved.yaml").read_bytes()).hexdigest()
    )
    assert manifest["depth_stream"]["seed"] is None
    assert manifest["depth_stream"]["rng"] is None
    assert manifest["depth_stream"]["model_version"] == "d435i_native_rgbd_clean_v1"
    assert not manifest["depth_stream"]["profile"]["noise"]["enabled"]
    assert manifest["depth_stream"]["invalid_value"] == 0

    boundaries = [
        loads(line) for line in (run / "observations.jsonl").read_text().splitlines()
    ]
    assert [entry["new_depth_indices"] for entry in boundaries] == [
        [0],
        [1, 2],
        [3, 4, 5],
    ]
    assert "clean" not in (run / "observations.jsonl").read_text()
    assert {p.name for p in (run / "observations").iterdir()} == {
        f"depth_{index:08d}.npz" for index in range(6)
    }
    report = ElementTree.parse(run / "ground_truth" / "diagnostics.svg")
    assert len(report.findall(".//{http://www.w3.org/2000/svg}image")) == 6

    engine = MuJoCoEngine()
    try:
        engine.load(config)
        policy_observation = engine.reset()
        policy_depth = next(
            slot.sample
            for slot in policy_observation.sensors
            if slot.sensor_id == "depth"
        )
        name = "depth_00000000.npz"
        with (
            np.load(run / "observations" / name, allow_pickle=False) as observed,
            np.load(run / "ground_truth" / name, allow_pickle=False) as clean,
        ):
            assert set(observed.files) == {
                "depth_mm",
                "depth_unit_m",
                "rgb",
                "rgb_frame_id",
                "valid_mask",
                "sensor_id",
                "source",
                "frame_id",
                "sample_index",
                "capture_time_ns",
                "available_time_ns",
                "schema_version",
                "episode_id",
            }
            expected = np.asarray(
                policy_depth.payload.values, dtype=np.float32
            ).reshape(policy_depth.payload.shape)
            np.testing.assert_array_equal(observed["valid_mask"], expected > 0)
            assert observed["depth_mm"].dtype == np.uint16
            np.testing.assert_allclose(
                observed["depth_mm"].astype(np.float64) / 1000,
                expected,
                atol=0.0005,
                rtol=0,
            )
            rgb = np.frombuffer(policy_depth.rgb.pixels, dtype=np.uint8).reshape(
                480, 640, 3
            )
            np.testing.assert_array_equal(observed["rgb"], rgb)
            assert not np.array_equal(observed["depth_mm"], clean["depth_mm"])
            assert (
                int(observed["capture_time_ns"]) == int(clean["capture_time_ns"]) == 0
            )
            assert 0 < observed["valid_mask"].mean() < clean["valid_mask"].mean()
    finally:
        engine.close()
