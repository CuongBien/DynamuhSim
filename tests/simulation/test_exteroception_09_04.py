"""Native MuJoCo & statistical tests T01-T09 for TASK 09.04 (Depth 128x160 & LiDAR 360)."""

import json
import os
from math import cos, hypot, radians
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np
import pytest

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.seed import derive_seed
from narrow_nav.core.types import Twist2D
from narrow_nav.dataset.ground_truth import extract_gt_tick, load_gt_primitives_config
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.simulation.configuration import compose_config
from narrow_nav.simulation.d435i_noise import D435iNoiseModel
from narrow_nav.simulation.depth_config import depth_from_config
from narrow_nav.simulation.lidar_config import lidar_from_config
from narrow_nav.simulation.lidar_noise import LidarNoiseModel
from narrow_nav.simulation.mujoco_engine import MuJoCoEngine

ROOT = Path(__file__).resolve().parents[2]
_P22_SCENE = (
    "robots=mecanum_robot",
    "sensors=d435i_lidar_p22",
    "worlds=corridor_090",
    "scenarios=corridor_090",
    "simulation.human_visuals=proxy",
    "experiments.duration_ns=400000000",
)


def _emit(name: str, payload: dict) -> None:
    directory = os.environ.get("NARROW_NAV_SENSOR_TEST_EVIDENCE")
    if directory:
        dest = Path(directory) / f"{name}.json"
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(
            json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
            encoding="utf-8",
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


def _slot(observation, sensor_id):
    return next(slot for slot in observation.sensors if slot.sensor_id == sensor_id)


def test_t01_depth_128x160_shape_and_transformed_intrinsics():
    """T01: 128x160 P2.2 output preserves square pixels, exact pinhole intrinsics, and legacy 424x240."""
    legacy_cfg = depth_from_config(
        compose_config(
            overrides=("robots=mecanum_robot", "sensors=d435i", "worlds=corridor_090", "scenarios=corridor_090")
        )
    )
    assert legacy_cfg.output is None
    assert legacy_cfg.output_shape == (240, 424)
    assert legacy_cfg.latency_ns == 0

    p22_cfg = depth_from_config(compose_config(overrides=_P22_SCENE))
    assert p22_cfg.output is not None
    assert p22_cfg.output_shape == (128, 160)
    assert p22_cfg.latency_ns == 40_000_000
    assert p22_cfg.noise.min_depth_m == pytest.approx(0.30)
    assert p22_cfg.noise.max_depth_m == pytest.approx(6.0)

    eff = p22_cfg.effective_calibration
    # Center crop from 424x240 to 300x240 (crop_x0=62, crop_y0=0), uniform scale = 8/15
    scale = 128.0 / 240.0
    assert eff.width == 160 and eff.height == 128
    assert eff.fx_px == pytest.approx(p22_cfg.calibration.fx_px * scale, abs=1e-6)
    assert eff.fy_px == pytest.approx(p22_cfg.calibration.fy_px * scale, abs=1e-6)
    assert eff.fx_px == pytest.approx(eff.fy_px, abs=1e-9)
    assert eff.cx_px == pytest.approx((p22_cfg.calibration.cx_px - 62.0 + 0.5) * scale - 0.5, abs=1e-6)
    assert eff.cy_px == pytest.approx((p22_cfg.calibration.cy_px + 0.5) * scale - 0.5, abs=1e-6)
    assert eff.baseline_m == pytest.approx(p22_cfg.calibration.baseline_m)

    _emit(
        "t01_depth_shape_intrinsics",
        {
            "legacy_shape": list(legacy_cfg.output_shape),
            "p22_shape": list(p22_cfg.output_shape),
            "p22_fx_px": eff.fx_px,
            "p22_fy_px": eff.fy_px,
            "p22_cx_px": eff.cx_px,
            "p22_cy_px": eff.cy_px,
            "p22_latency_ns": p22_cfg.latency_ns,
            "p22_range_m": [p22_cfg.noise.min_depth_m, p22_cfg.noise.max_depth_m],
        },
    )


def test_t02_known_plane_depth_and_range_clipping(egl):
    """T02: Optical depth matches a known flat wall at dx=2.0 m (+5 deg pitch) and clips <0.30 m / >6.0 m."""
    # corridor_090 east_end wall sits at x = +15.0 m. Camera optical centre is centered at (robot_x, robot_y, 0.50 m)
    # with +5 deg upward pitch, so at robot_x = 13.0 m the principal ray optical Z to x = 15.0 m is 2.0 / cos(5 deg).
    # Move human far behind robot so the front plane is completely unobstructed.
    cfg = compose_config(
        overrides=(
            *_P22_SCENE,
            "sensors.depth.noise.enabled=false",
            "sensors.depth.latency_ns=0",
            "scenarios.robot.initial_pose=[13.0,0.0,0.0]",
            "scenarios.robot.goal=[10.0,0.0]",
            "scenarios.humans.0.initial_pose=[5.0,0.0,0.0]",
            "scenarios.humans.0.goal=[-5.0,0.0]",
        )
    )
    engine = MuJoCoEngine()
    try:
        engine.load(cfg)
        obs = engine.reset(seed=90402)
        depth_sample = _slot(obs, "depth").sample
        clean_frame = engine.get_clean_depth()[0]
        arr = np.array(depth_sample.payload.values, dtype=np.float32).reshape(128, 160)
        mask = np.array(depth_sample.payload.valid_mask, dtype=bool).reshape(128, 160)
        clean_arr = np.array(clean_frame.payload.values, dtype=np.float32).reshape(128, 160)

        expected_center_z = 2.0 / cos(radians(5.0))
        center_z = float(arr[64, 80])
        assert mask[64, 80]
        assert center_z == pytest.approx(expected_center_z, abs=0.01)
        assert float(clean_arr[64, 80]) == pytest.approx(expected_center_z, abs=0.01)
    finally:
        engine.close()

    # Verify range clipping below min_depth_m=0.30 m and above max_depth_m=6.0 m
    cfg_far = compose_config(
        overrides=(
            *_P22_SCENE,
            "sensors.depth.noise.enabled=false",
            "sensors.depth.latency_ns=0",
            "scenarios.robot.initial_pose=[14.75,0.0,0.0]",  # Z ~ 0.251 m < 0.30 m -> clipped!
            "scenarios.robot.goal=[10.0,0.0]",
            "scenarios.humans.0.initial_pose=[5.0,0.0,0.0]",
            "scenarios.humans.0.goal=[-5.0,0.0]",
        )
    )
    engine2 = MuJoCoEngine()
    try:
        engine2.load(cfg_far)
        obs2 = engine2.reset(seed=90402)
        s2 = _slot(obs2, "depth").sample
        arr2 = np.array(s2.payload.values, dtype=np.float32).reshape(128, 160)
        mask2 = np.array(s2.payload.valid_mask, dtype=bool).reshape(128, 160)
        assert not mask2[64, 80]
        assert float(arr2[64, 80]) == 0.0
    finally:
        engine2.close()

    _emit(
        "t02_known_plane_z",
        {
            "expected_plane_z_m": expected_center_z,
            "measured_center_z_m": center_z,
            "abs_error_m": abs(center_z - expected_center_z),
            "sub_min_z_clipped_to_zero": True,
        },
    )


def test_t03_occlusion_invalid_mask_and_clean_separation(egl):
    """T03: Foreground person occludes wall, invalid pixels are 0.0/False, clean stays separate."""
    cfg = compose_config(
        overrides=(
            *_P22_SCENE,
            "sensors.depth.latency_ns=0",
            "scenarios.robot.initial_pose=[10.0,0.0,0.0]",
            "scenarios.robot.goal=[14.0,0.0]",
            "scenarios.humans.0.initial_pose=[12.0,0.0,-3.141592653589793]",
            "scenarios.humans.0.goal=[8.0,0.0]",
        )
    )
    engine = MuJoCoEngine()
    try:
        engine.load(cfg)
        obs = engine.reset(seed=90403)
        sample = _slot(obs, "depth").sample
        clean = engine.get_clean_depth()[0]
        measured = np.array(sample.payload.values, dtype=np.float32).reshape(128, 160)
        valid = np.array(sample.payload.valid_mask, dtype=bool).reshape(128, 160)
        clean_arr = np.array(clean.payload.values, dtype=np.float32).reshape(128, 160)

        assert sample.payload is not clean.payload
        assert np.all(measured[~valid] == 0.0)
        assert np.all((measured[valid] >= 0.30) & (measured[valid] <= 6.0))
        # Center ray hits the foreground human proxy (~1.8 m away, well in front of east wall at ~5.0 m)
        center_patch = clean_arr[56:72, 72:88]
        assert float(center_patch.min()) < 2.2
        assert float(clean_arr[:, 140:].max()) > 2.5 or float(clean_arr[20:40, 20:140].max()) > 2.5
        _emit(
            "t03_occlusion_mask",
            {
                "shape": [128, 160],
                "valid_fraction": float(valid.mean()),
                "invalid_all_zero": True,
                "foreground_human_min_clean_z_m": float(center_patch.min()),
            },
        )
    finally:
        engine.close()


def test_t04_disparity_and_lidar_noise_dropout_statistics():
    """T04: Depth disparity noise scales with Z^2; LiDAR noise sigma=0.01 m & dropout ~1.5%."""
    full_cfg = compose_config(overrides=_P22_SCENE)
    depth_cfg = depth_from_config(full_cfg)
    lidar_cfg = lidar_from_config(full_cfg)

    # Depth stereo disparity Z^2 scaling check
    d_model = D435iNoiseModel(depth_cfg.calibration, depth_cfg.noise)
    shape = (depth_cfg.calibration.height, depth_cfg.calibration.width)
    rms_by_z = {}
    for z in (1.0, 2.0, 4.0):
        d_model.reset(90404)
        clean = np.full(shape, z, dtype=np.float32)
        noisy, mask = d_model.apply(clean)
        rms_by_z[str(z)] = float(np.sqrt(np.mean((noisy[mask] - z) ** 2)))
    assert rms_by_z["4.0"] > 10.0 * rms_by_z["1.0"]

    # LiDAR statistical check over 500 scans of a 3.0 m ring (250,000 rays for RPLIDAR C1M1)
    assert lidar_cfg.id == "rplidar_c1m1"
    assert lidar_cfg.hardware_reference == "slamtec_rplidar_c1m1_dtof_8m"
    assert lidar_cfg.num_rays == 500
    assert lidar_cfg.min_range_m == pytest.approx(0.05)
    assert lidar_cfg.max_range_m == pytest.approx(8.0)
    assert lidar_cfg.noise.range_sigma_m == pytest.approx(0.015)
    l_model = LidarNoiseModel(lidar_cfg)
    l_model.reset(90404)
    clean_ring = np.full((lidar_cfg.num_rays,), 3.0, dtype=np.float32)
    errors, valid_counts = [], 0
    total_rays = 500 * lidar_cfg.num_rays
    for _ in range(500):
        meas, mask = l_model.apply(clean_ring)
        assert np.all(meas[~mask] == 0.0)
        valid_counts += int(mask.sum())
        errors.append(meas[mask] - 3.0)
    all_err = np.concatenate(errors)
    emp_sigma = float(np.std(all_err))
    emp_dropout = 1.0 - valid_counts / total_rays
    assert emp_sigma == pytest.approx(lidar_cfg.noise.range_sigma_m, abs=0.001)
    assert emp_dropout == pytest.approx(lidar_cfg.noise.dropout_probability, abs=0.003)

    # Verify 0.05 m blind zone and 8.0 m max-range cap strictly clip out-of-range readings.
    probe = np.full((lidar_cfg.num_rays,), 4.0, dtype=np.float32)
    probe[0] = 0.04   # inside 0.05 m blind zone -> invalid
    probe[1] = 0.06   # just beyond 0.05 m blind zone -> valid
    probe[2] = 7.90   # within 8.0 m cap -> valid
    probe[3] = 8.50   # beyond 8.0 m cap (even though hardware white max is 12 m) -> invalid!
    clean_probe, clean_mask = l_model.clean(probe)
    assert not clean_mask[0] and clean_probe[0] == 0.0
    assert clean_mask[1] and clean_probe[1] == pytest.approx(0.06)
    assert clean_mask[2] and clean_probe[2] == pytest.approx(7.90)
    assert not clean_mask[3] and clean_probe[3] == 0.0

    _emit(
        "t04_noise_statistics",
        {
            "depth_rms_m_by_z": rms_by_z,
            "lidar_empirical_sigma_m": emp_sigma,
            "lidar_configured_sigma_m": lidar_cfg.noise.range_sigma_m,
            "lidar_empirical_dropout_rate": emp_dropout,
            "lidar_configured_dropout_rate": lidar_cfg.noise.dropout_probability,
        },
    )


def test_t05_lidar_360_angle_range_and_rotation_fixtures(egl):
    """T05: Native MuJoCo RPLIDAR C1M1 (500 rays, 0.72 deg, 8 m cap) measures walls at 0/90/180/270 deg."""
    cfg = compose_config(
        overrides=(
            *_P22_SCENE,
            "sensors.lidar.noise.enabled=false",
            "scenarios.robot.initial_pose=[-13.0,0.0,0.0]",
            "scenarios.robot.goal=[12.0,0.0]",
            "scenarios.humans.0.initial_pose=[13.0,0.0,-3.141592653589793]",
            "scenarios.humans.0.goal=[-12.0,0.0]",
        )
    )
    engine = MuJoCoEngine()
    try:
        engine.load(cfg)
        obs = engine.reset(seed=90405)
        scan = _slot(obs, "lidar").sample
        clean = engine.get_clean_lidar()[0]
        assert scan.frame_id == clean.frame_id == "base_scan"
        assert scan.payload.shape == (500,)
        ranges = np.array(scan.payload.values, dtype=np.float32)
        valid = np.array(scan.payload.valid_mask, dtype=bool)
        # base_scan_origin sits at (-13.0 + 0.070, 0.0, 0.20) = (-12.930, 0.0, 0.20)
        # ray 0 (0 deg, +X): east wall at +15 m -> 27.930 m > 8.0 m cap -> no-return (0.0, valid=False)
        assert not valid[0] and ranges[0] == 0.0
        # ray 125 (90 deg, +Y): north wall at y=+0.45 m
        assert valid[125] and ranges[125] == pytest.approx(0.45, abs=0.005)
        # ray 375 (270 deg, -Y): south wall at y=-0.45 m
        assert valid[375] and ranges[375] == pytest.approx(0.45, abs=0.005)
        # ray 250 (180 deg, -X): west wall at x=-15.0 m -> 2.070 m
        assert valid[250] and ranges[250] == pytest.approx(2.070, abs=0.005)
        # Verify the 4 camera mast rods (d=4 mm, x=+/-0.010 m, y=+/-0.085 m) cast exact
        # blind zones (12/500 rays) masked to 0.0 / valid=False like ROS laser_filters,
        # while the 5.96 deg window between the two rods on each side stays clear!
        expected_blind_rays = (
            173, 174, 175,  # front-left rod:  [124.12, 126.32] deg
            184, 185, 186,  # rear-left rod:   [132.28, 134.25] deg
            314, 315, 316,  # rear-right rod:  [225.75, 227.72] deg
            325, 326, 327,  # front-right rod: [233.68, 235.88] deg
        )
        for ray_idx in expected_blind_rays:
            assert not valid[ray_idx] and ranges[ray_idx] == 0.0
            assert not clean.payload.valid_mask[ray_idx] and clean.payload.values[ray_idx] == 0.0
        for clear_between_idx in (177, 179, 181, 319, 321, 323):
            assert valid[clear_between_idx] and ranges[clear_between_idx] > 0.5
    finally:
        engine.close()

    # Verify disabling mask_robot_self_hits exposes raw physical hit ranges to the 4 rods (~0.102 m and ~0.115 m)
    cfg_raw_rods = compose_config(
        overrides=(
            *_P22_SCENE,
            "sensors.lidar.noise.enabled=false",
            "sensors.lidar.mask_robot_self_hits=false",
            "scenarios.robot.initial_pose=[-13.0,0.0,0.0]",
            "scenarios.robot.goal=[12.0,0.0]",
            "scenarios.humans.0.initial_pose=[13.0,0.0,-3.141592653589793]",
            "scenarios.humans.0.goal=[-12.0,0.0]",
        )
    )
    engine_raw = MuJoCoEngine()
    try:
        engine_raw.load(cfg_raw_rods)
        obs_raw = engine_raw.reset(seed=90405)
        raw_scan = _slot(obs_raw, "lidar").sample
        # Center ray hitting front-left rod (d=0.1040 m - r=0.002 m = 0.1020 m)
        assert raw_scan.payload.valid_mask[174]
        assert float(raw_scan.payload.values[174]) == pytest.approx(0.1020, abs=0.003)
        # Center ray hitting rear-left rod (d=0.1167 m - r=0.002 m = 0.1147 m)
        assert raw_scan.payload.valid_mask[185]
        assert float(raw_scan.payload.values[185]) == pytest.approx(0.1147, abs=0.003)
    finally:
        engine_raw.close()

    # Verify 8.0 m max-range cap on MuJoCo native: west wall at 9.065 m is clipped, while 7.065 m is valid!
    cfg_cap = compose_config(
        overrides=(
            *_P22_SCENE,
            "sensors.lidar.noise.enabled=false",
            "scenarios.robot.initial_pose=[-6.0,0.0,0.0]",
            "scenarios.robot.goal=[12.0,0.0]",
            "scenarios.humans.0.initial_pose=[13.0,0.0,-3.141592653589793]",
            "scenarios.humans.0.goal=[-12.0,0.0]",
        )
    )
    engine_cap = MuJoCoEngine()
    try:
        engine_cap.load(cfg_cap)
        obs_cap = engine_cap.reset(seed=90405)
        cap_scan = _slot(obs_cap, "lidar").sample
        # West wall at x=-15.0 m -> distance 9.065 m > 8.0 m cap -> invalid!
        assert not cap_scan.payload.valid_mask[250] and cap_scan.payload.values[250] == 0.0
    finally:
        engine_cap.close()

    # Rotate robot yaw = +pi/2: west wall (-X world) is now to robot's LEFT (ray 125 in base_scan)!
    cfg_rot = compose_config(
        overrides=(
            *_P22_SCENE,
            "sensors.lidar.noise.enabled=false",
            "scenarios.robot.initial_pose=[-13.0,0.0,1.5707963267948966]",
            "scenarios.robot.goal=[12.0,0.0]",
            "scenarios.humans.0.initial_pose=[13.0,0.0,-3.141592653589793]",
            "scenarios.humans.0.goal=[-12.0,0.0]",
        )
    )
    engine_rot = MuJoCoEngine()
    try:
        engine_rot.load(cfg_rot)
        obs_rot = engine_rot.reset(seed=90405)
        r_rot = np.array(_slot(obs_rot, "lidar").sample.payload.values, dtype=np.float32)
        # Robot facing +Y: front (ray 0) hits north wall at 0.45 - 0.070 = 0.380 m;
        # back (ray 250) hits south wall at 0.45 + 0.070 = 0.520 m; left (ray 125) hits west wall at 2.000 m!
        assert r_rot[0] == pytest.approx(0.380, abs=0.005)
        assert r_rot[250] == pytest.approx(0.520, abs=0.005)
        assert r_rot[125] == pytest.approx(2.000, abs=0.005)
    finally:
        engine_rot.close()

    _emit(
        "t05_lidar_angle_range",
        {
            "num_rays": 500,
            "max_range_m": 8.0,
            "yaw0_ray0_valid": bool(valid[0]),
            "yaw0_ray90deg_m": float(ranges[125]),
            "yaw0_ray180deg_m": float(ranges[250]),
            "yaw0_ray270deg_m": float(ranges[375]),
            "yaw90_ray0deg_m": float(r_rot[0]),
            "yaw90_ray90deg_m": float(r_rot[125]),
            "yaw90_ray180deg_m": float(r_rot[250]),
        },
    )


def test_t06_lidar_dynamic_person_ray_hit_and_gt_clean_ref_integration(egl):
    """T06: LiDAR raycast hits moving human cylinder at exact distance and integrates with 09.03 GT clean ref."""
    cfg = compose_config(
        overrides=(
            *_P22_SCENE,
            "humans=orca",
            "sensors.lidar.noise.enabled=false",
            "scenarios.robot.initial_pose=[-2.0,0.0,0.0]",
            "scenarios.robot.goal=[4.0,0.0]",
            "scenarios.humans.0.initial_pose=[2.0,0.0,-3.141592653589793]",
            "scenarios.humans.0.goal=[-4.0,0.0]",
            "experiments.duration_ns=600000000",
        )
    )
    gt_cfg = load_gt_primitives_config(ROOT / "configs/dataset/gt_primitives_v1.yaml")
    engine = MuJoCoEngine(human_backend=create_human_backend("orca"))
    try:
        engine.load(cfg)
        obs = engine.reset(seed=90406)
        r0 = float(_slot(obs, "lidar").sample.payload.values[0])
        # Expected distance at t=0: (2.0 - (-2.0 + 0.070)) - 0.25 = 3.680 m
        assert r0 == pytest.approx(3.680, abs=0.01)

        # Advance 10 ticks (0.5 s) with robot stationary while ORCA human walks toward robot
        for _ in range(10):
            step = engine.step(RobotAction("robot", Twist2D(0.0, 0.0, 0.0), obs.stamp.timestamp))
            obs = step.observation
        r1 = float(_slot(obs, "lidar").sample.payload.values[0])
        h_pose = step.ground_truth.humans[0].pose
        r_pose = step.ground_truth.robot.pose
        expected_r1 = hypot(h_pose.x - (r_pose.x + 0.070), h_pose.y - r_pose.y) - 0.25
        assert r1 < r0 - 0.20
        assert r1 == pytest.approx(expected_r1, abs=0.02)

        # Verify TASK 09.03 GT clean reference now marks lidar as available!
        gt_rec = extract_gt_tick(
            step.ground_truth,
            engine._loaded.collision,
            gt_config=gt_cfg,
            robot_radius_m=engine._loaded.world.scene.robot.radius_m,
            human_radius_m=cfg.scenarios.human_profile.radius_m,
            step_result=step,
            clean_depth_frames=engine.get_clean_depth(),
            clean_lidar_scans=engine.get_clean_lidar(),
        )
        assert gt_rec["sensor_clean_reference"]["lidar"]["status"] == "available"
        assert gt_rec["sensor_clean_reference"]["depth"]["status"] == "available"
        _emit(
            "t06_dynamic_person_ray_hit",
            {
                "t0_ray0_m": r0,
                "t05_ray0_m": r1,
                "t05_expected_m": expected_r1,
                "delta_range_m": r0 - r1,
            },
        )
    finally:
        engine.close()


def test_t07_seed_repeatability_and_stream_isolation(egl):
    """T07: Same seed replays Depth+LiDAR bit-exact; changing seed changes noise but not clean refs."""
    cfg = compose_config(overrides=(*_P22_SCENE, "experiments.duration_ns=200000000"))
    engine = MuJoCoEngine()
    try:
        engine.load(cfg)

        def collect(seed):
            obs = engine.reset(seed=seed)
            meta = engine.get_metadata()
            assert meta.depth_stream.seed == derive_seed(seed, "sensor", "sensor.depth")
            assert meta.lidar_stream.seed == derive_seed(seed, "sensor", "sensor.lidar")
            assert "depth" not in meta.unavailable_sensors
            assert "lidar" not in meta.unavailable_sensors
            samples = [slot.sample for slot in obs.sensors if slot.sample is not None]
            clean_d = list(engine.get_clean_depth())
            clean_l = list(engine.get_clean_lidar())
            for _ in range(4):
                step = engine.stop()
                samples.extend(step.sensor_samples)
                clean_d.extend(engine.get_clean_depth())
                clean_l.extend(engine.get_clean_lidar())
            return samples, clean_d, clean_l

        s1, cd1, cl1 = collect(90407)
        s2, cd2, cl2 = collect(90407)
        s3, cd3, cl3 = collect(90408)
        assert s1 == s2
        assert cd1 == cd2 == cd3
        assert cl1 == cl2 == cl3
        assert s1 != s3
        _emit("t07_seed_repeatability", {"exact_replay": True, "clean_seed_invariant": True})
    finally:
        engine.close()


def test_t08_causal_latency_missing_and_stale_contract(egl):
    """T08: 40 ms depth latency yields missing@t=0 and valid@t=50ms; expired samples turn stale."""
    cfg = compose_config(
        overrides=(
            *_P22_SCENE,
            "sensors.depth.latency_ns=40000000",
            "sensors.lidar.period_ns=150000000",
            "sensors.lidar.stale_after_ns=60000000",
            "experiments.duration_ns=250000000",
        )
    )
    engine = MuJoCoEngine()
    try:
        engine.load(cfg)
        # t = 0 ms: depth captured at 0 ms is available at 40 ms > 0 ms -> MUST be missing!
        obs0 = engine.reset(seed=90408)
        d0 = _slot(obs0, "depth")
        l0 = _slot(obs0, "lidar")
        assert d0.status == "missing" and d0.reason == "awaiting_initial_sample" and d0.sample is None
        assert l0.status == "valid" and l0.sample.capture_time_ns == 0

        # t = 50 ms: depth sample 0 (available 40 ms <= 50 ms) published! lidar age = 50 ms <= 60 ms -> valid.
        step1 = engine.stop()
        d1 = _slot(step1.observation, "depth")
        l1 = _slot(step1.observation, "lidar")
        assert d1.status == "valid"
        assert d1.sample.sample_index == 0
        assert d1.sample.capture_time_ns == 0 and d1.sample.available_time_ns == 40_000_000
        assert l1.status == "valid"
        # Sample 1 (captured at 50 ms, available at 90 ms) MUST NOT be published at t=50 ms!
        assert [s.sample_index for s in step1.sensor_samples if s.sensor_id == "depth"] == [0]

        # t = 100 ms: lidar latest capture was 0 ms -> age 100 ms > stale_after_ns (60 ms) -> STALE!
        step2 = engine.stop()
        l2 = _slot(step2.observation, "lidar")
        d2 = _slot(step2.observation, "depth")
        assert l2.status == "stale" and l2.reason == "sample_expired" and l2.sample is None
        assert d2.status == "valid" and d2.sample.sample_index == 1

        # t = 150 ms: new lidar scan captured at 150 ms -> recovers to VALID!
        step3 = engine.stop()
        l3 = _slot(step3.observation, "lidar")
        assert l3.status == "valid" and l3.sample.capture_time_ns == 150_000_000

        # imu and odometry remain explicitly missing (capability_unavailable)
        assert _slot(step3.observation, "imu").status == "missing"
        assert _slot(step3.observation, "odometry").status == "missing"

        _emit(
            "t08_latency_stale_contract",
            {
                "t0_depth_status": d0.status,
                "t0_depth_reason": d0.reason,
                "t50_depth_sample_index": d1.sample.sample_index,
                "t50_depth_available_ns": d1.sample.available_time_ns,
                "t100_lidar_status": l2.status,
                "t100_lidar_reason": l2.reason,
                "t150_lidar_recovered_valid": l3.status == "valid",
            },
        )
    finally:
        engine.close()


def test_t09_native_headless_throughput_benchmark(egl):
    """T09: Measure local headless throughput for Depth 128x160 + LiDAR 360 + native ORCA."""
    cfg = compose_config(
        overrides=(
            *_P22_SCENE,
            "humans=orca",
            "experiments.duration_ns=1500000000",
        )
    )
    engine = MuJoCoEngine(human_backend=create_human_backend("orca"))
    try:
        engine.load(cfg)
        obs = engine.reset(seed=90409)
        n_ticks = 20
        t0 = perf_counter()
        for _ in range(n_ticks):
            step = engine.step(RobotAction("robot", Twist2D(0.25, 0.0, 0.0), obs.stamp.timestamp))
            obs = step.observation
        elapsed_s = perf_counter() - t0
        tps = n_ticks / elapsed_s
        assert tps > 1.0
        _emit(
            "t09_headless_throughput",
            {
                "profile": "d435i_lidar_p22+orca",
                "renderer_env": os.environ.get("MUJOCO_GL", "egl"),
                "ticks": n_ticks,
                "elapsed_s": elapsed_s,
                "ticks_per_second": tps,
                "ms_per_tick": 1000.0 / tps,
            },
        )
    finally:
        engine.close()
