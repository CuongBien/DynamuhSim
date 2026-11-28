"""TASK 09.05 tests (T01-T09): IMU, Wheel Encoders & Sensor-Only Odometry.

Covers:
- T01: Stationary IMU convention (specific force +9.81 m/s^2 on +Z in imu_link, zero gyro)
- T02: Straight longitudinal motion (vx, wheel order, FK, odom x)
- T03: Lateral Mecanum strafe (vy, opposing wheel pattern, odom y)
- T04: Pure rotation and yaw wrap across +-pi
- T05: Wheel slip, physical qvel != actuator ctrl, and analytical EKF PSD covariance growth
- T06: Multi-segment odometry vs GT drift / ATE / RPE, D=6/D=16 feature builder, GT clean refs
- T07: Reset and seed repeatability (same seed bit-exact, different seed diverges noise only)
- T08: No privileged GT injection (world spawn invariance + policy no-GT guard + config guard)
- T09: Full P2.2 5-sensor stack (depth+lidar+imu+wheel_encoder+odometry) & passive control regression
"""

from __future__ import annotations

import json
import os
from math import pi
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.observations import Observation, SensorObservation
from narrow_nav.core.types import Twist2D
from narrow_nav.dataset.ground_truth import (
    assert_policy_input_excludes_gt,
    export_policy_observation_bundle,
    extract_gt_tick,
    load_gt_primitives_config,
)
from narrow_nav.dataset.proprioception import (
    build_proprioception_feature,
    compute_ate_rpe,
)
from narrow_nav.simulation.configuration import compose_config, drive_from_config
from narrow_nav.simulation.mujoco_engine import MuJoCoEngine
from narrow_nav.simulation.proprioception_config import (
    IMU_FRAME_ID,
    IMU_SENSOR_ID,
    ODOMETRY_FRAME_ID,
    ODOMETRY_PAYLOAD_SIZE,
    ODOMETRY_SENSOR_ID,
    WHEEL_ENCODER_FRAME_ID,
    WHEEL_ENCODER_SENSOR_ID,
    parse_odometry_payload,
)

ROOT = Path(__file__).resolve().parents[2]
GT_YAML = ROOT / "configs/dataset/gt_primitives_v1.yaml"

BASE_PROPRIO_OVERRIDES = (
    "worlds=corridor",
    "scenarios=head_on",
    "robots=mecanum_robot",
    "experiments=smoke",
    "sensors=proprioception_p22",
    "simulation.observation_sensors=[imu,wheel_encoder,odometry]",
    "experiments.duration_ns=8000000000",
)


def _record_evidence(name: str, payload: dict[str, Any]) -> None:
    out_dir = os.environ.get("NARROW_NAV_PROPRIO_TEST_EVIDENCE")
    if not out_dir:
        return
    path = Path(out_dir)
    path.mkdir(parents=True, exist_ok=True)
    (path / f"{name}.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8"
    )


def _slot_sample(obs: Observation, sensor_id: str) -> SensorObservation:
    slot = next(s for s in obs.sensors if s.sensor_id == sensor_id)
    assert slot.status == "valid", f"{sensor_id} slot status={slot.status} ({slot.reason})"
    assert slot.sample is not None
    return slot.sample


def _step_twist(
    engine: MuJoCoEngine, vx: float, vy: float, wz: float
):
    truth = engine.get_ground_truth()
    return engine.step(
        RobotAction(
            truth.robot.entity_id,
            Twist2D(vx, vy, wz),
            truth.stamp.timestamp,
        )
    )


def test_t01_stationary_imu_convention_and_noise():
    """T01: Stationary robot reports [0, 0, +9.81] m/s^2 specific force and ~0 gyro in imu_link."""
    # Ideal mode first to verify exact gravity convention
    cfg_ideal = compose_config(
        overrides=(
            *BASE_PROPRIO_OVERRIDES,
            "sensors.imu.noise.enabled=false",
            "sensors.wheel_encoder.noise.enabled=false",
        )
    )
    engine = MuJoCoEngine()
    try:
        engine.load(cfg_ideal)
        obs0 = engine.reset(seed=101)
        meta = engine.get_metadata()
        assert meta.imu_stream is not None
        assert meta.imu_stream.gravity_convention == "specific_force_plus_z_up"
        assert meta.imu_stream.frame_id == IMU_FRAME_ID
        assert meta.wheel_encoder_stream is not None
        assert meta.odometry_stream is not None
        assert "imu" not in meta.unavailable_sensors
        assert "wheel_encoder" not in meta.unavailable_sensors
        assert "odometry" not in meta.unavailable_sensors

        imu0 = _slot_sample(obs0, IMU_SENSOR_ID)
        assert imu0.frame_id == IMU_FRAME_ID
        assert imu0.source == "imu_6axis_ideal"
        assert imu0.payload is not None and imu0.payload.shape == (6,)

        accel_samples = []
        gyro_samples = []
        for _ in range(10):
            res = _step_twist(engine, 0.0, 0.0, 0.0)
            imu_s = _slot_sample(res.observation, IMU_SENSOR_ID)
            arr = np.asarray(imu_s.payload.values, dtype=np.float64)
            accel_samples.append(arr[:3])
            gyro_samples.append(arr[3:])
            # Clean reference matches ideal observation identically
            clean_imu = engine.get_clean_imu()[-1]
            np.testing.assert_allclose(arr, clean_imu.payload.values, atol=1e-12)

        mean_acc = np.mean(accel_samples, axis=0)
        mean_gyro = np.mean(gyro_samples, axis=0)
        assert abs(mean_acc[0]) < 0.05
        assert abs(mean_acc[1]) < 0.05
        assert abs(mean_acc[2] - 9.81) < 0.05
        assert float(np.linalg.norm(mean_gyro)) < 0.01

        odom_end = parse_odometry_payload(_slot_sample(res.observation, ODOMETRY_SENSOR_ID).payload)
        assert float(np.linalg.norm(odom_end["pose_est_odom"][:2])) < 1e-3
        assert abs(float(odom_end["pose_est_odom"][2])) < 1e-3
    finally:
        engine.close()

    # Noisy mode: stationary samples remain near +9.81 m/s^2 with nonzero stochastic noise
    cfg_noisy = compose_config(overrides=BASE_PROPRIO_OVERRIDES)
    engine = MuJoCoEngine()
    try:
        engine.load(cfg_noisy)
        engine.reset(seed=101)
        noisy_vals = []
        clean_vals = []
        for _ in range(20):
            res = _step_twist(engine, 0.0, 0.0, 0.0)
            imu_s = _slot_sample(res.observation, IMU_SENSOR_ID)
            assert imu_s.source == "imu_6axis_noisy"
            noisy_vals.append(np.asarray(imu_s.payload.values, dtype=np.float64))
            clean_vals.append(
                np.asarray(engine.get_clean_imu()[-1].payload.values, dtype=np.float64)
            )
        diffs = np.asarray(noisy_vals) - np.asarray(clean_vals)
        assert float(np.std(diffs[:, 2])) > 0.002
        assert abs(float(np.mean(np.asarray(noisy_vals)[:, 2])) - 9.81) < 0.15
        _record_evidence(
            "t01_stationary_imu",
            {
                "ideal_mean_accel_mps2": mean_acc.tolist(),
                "ideal_mean_gyro_radps": mean_gyro.tolist(),
                "noisy_mean_az_mps2": float(np.mean(np.asarray(noisy_vals)[:, 2])),
                "noisy_std_az_mps2": float(np.std(diffs[:, 2])),
                "gravity_convention": "specific_force_plus_z_up",
            },
        )
    finally:
        engine.close()


def test_t02_straight_motion_fk_and_schedule():
    """T02: Straight +X command produces positive wheel velocities, positive odom X, near-zero Y/yaw."""
    cfg = compose_config(
        overrides=(
            *BASE_PROPRIO_OVERRIDES,
            "sensors.imu.noise.enabled=false",
            "sensors.wheel_encoder.noise.enabled=false",
        )
    )
    drive = drive_from_config(cfg)
    engine = MuJoCoEngine()
    try:
        engine.load(cfg)
        engine.reset(seed=202)
        for _ in range(30):  # 1.5 s at 20 Hz control
            res = _step_twist(engine, 0.4, 0.0, 0.0)
            # 100 Hz sensors inside 50 ms control tick -> 5 samples per sensor per tick
            imu_tick = [s for s in res.sensor_samples if s.sensor_id == IMU_SENSOR_ID]
            enc_tick = [
                s for s in res.sensor_samples if s.sensor_id == WHEEL_ENCODER_SENSOR_ID
            ]
            odom_tick = [
                s for s in res.sensor_samples if s.sensor_id == ODOMETRY_SENSOR_ID
            ]
            assert len(imu_tick) == 5
            assert len(enc_tick) == 5
            assert len(odom_tick) == 5

        enc_s = _slot_sample(res.observation, WHEEL_ENCODER_SENSOR_ID)
        assert enc_s.frame_id == WHEEL_ENCODER_FRAME_ID
        wheels = np.asarray(enc_s.payload.values, dtype=np.float64)
        assert wheels.shape == (4,)
        assert np.all(wheels > 5.0)
        # Forward kinematics matches twist estimate
        fk = drive.forward_kinematics(tuple(float(w) for w in wheels))
        odom = parse_odometry_payload(
            _slot_sample(res.observation, ODOMETRY_SENSOR_ID).payload
        )
        assert abs(odom["twist_est_base"][0] - fk.linear_x) < 1e-9
        assert abs(odom["twist_est_base"][1] - fk.linear_y) < 1e-9
        assert odom["pose_est_odom"][0] > 0.40
        assert abs(odom["pose_est_odom"][1]) < 0.05
        assert abs(odom["pose_est_odom"][2]) < 0.05

        clean_odom = np.asarray(
            engine.get_clean_odometry()[-1].payload.values, dtype=np.float64
        )
        assert clean_odom[0] > 0.40
        assert abs(odom["pose_est_odom"][0] - clean_odom[0]) < 0.08
        _record_evidence(
            "t02_straight",
            {
                "final_wheels_radps": wheels.tolist(),
                "odom_pose_est": odom["pose_est_odom"].tolist(),
                "clean_odom_pose": clean_odom[:3].tolist(),
                "odom_twist_est": odom["twist_est_base"].tolist(),
            },
        )
    finally:
        engine.close()


def test_t03_lateral_mecanum_strafe():
    """T03: Pure lateral +Y strafe produces opposing Mecanum wheel pattern and +Y odom motion."""
    cfg = compose_config(
        overrides=(
            *BASE_PROPRIO_OVERRIDES,
            "sensors.imu.noise.enabled=false",
            "sensors.wheel_encoder.noise.enabled=false",
        )
    )
    drive = drive_from_config(cfg)
    # Algebraic inverse verification on DriveProfile
    for twist in (Twist2D(0.4, 0.0, 0.0), Twist2D(0.0, 0.35, 0.0), Twist2D(0.2, -0.15, 0.8)):
        w = drive.wheel_speeds(twist)
        rec = drive.forward_kinematics(w)
        assert abs(rec.linear_x - twist.linear_x) < 1e-12
        assert abs(rec.linear_y - twist.linear_y) < 1e-12
        assert abs(rec.angular_z - twist.angular_z) < 1e-12

    engine = MuJoCoEngine()
    try:
        engine.load(cfg)
        engine.reset(seed=303)
        for _ in range(16):  # 0.8 s strafing left in 2.2 m corridor (staying clear of walls)
            res = _step_twist(engine, 0.0, 0.30, 0.0)
        enc_s = _slot_sample(res.observation, WHEEL_ENCODER_SENSOR_ID)
        wheels = np.asarray(enc_s.payload.values, dtype=np.float64)
        # Mecanum +vy pattern: (-w, +w, +w, -w) for (FL, FR, RL, RR)
        assert wheels[0] < -3.0 and wheels[3] < -3.0
        assert wheels[1] > 3.0 and wheels[2] > 3.0

        odom = parse_odometry_payload(
            _slot_sample(res.observation, ODOMETRY_SENSOR_ID).payload
        )
        clean_odom = np.asarray(
            engine.get_clean_odometry()[-1].payload.values, dtype=np.float64
        )
        assert odom["pose_est_odom"][1] > 0.12
        assert clean_odom[1] > 0.12
        assert abs(odom["pose_est_odom"][0]) < 0.05
        assert abs(odom["pose_est_odom"][2]) < 0.08
        _record_evidence(
            "t03_lateral",
            {
                "final_wheels_radps": wheels.tolist(),
                "odom_pose_est": odom["pose_est_odom"].tolist(),
                "clean_odom_pose": clean_odom[:3].tolist(),
            },
        )
    finally:
        engine.close()


def test_t04_rotation_and_yaw_wrap_across_pi():
    """T04: Pure rotation crosses +pi -> -pi cleanly in IMU gyro_z, encoder wz, and odom yaw."""
    cfg = compose_config(
        overrides=(
            *BASE_PROPRIO_OVERRIDES,
            "sensors.imu.noise.enabled=false",
            "sensors.wheel_encoder.noise.enabled=false",
        )
    )
    engine = MuJoCoEngine()
    try:
        engine.load(cfg)
        engine.reset(seed=404)
        yaws_est = []
        yaws_gt = []
        gyro_zs = []
        for _ in range(70):  # 3.5 s * 1.2 rad/s ~ 4.2 rad > pi
            res = _step_twist(engine, 0.0, 0.0, 1.2)
            imu_arr = np.asarray(
                _slot_sample(res.observation, IMU_SENSOR_ID).payload.values,
                dtype=np.float64,
            )
            gyro_zs.append(float(imu_arr[5]))
            odom = parse_odometry_payload(
                _slot_sample(res.observation, ODOMETRY_SENSOR_ID).payload
            )
            yaw_est = float(odom["pose_est_odom"][2])
            yaw_gt = float(engine.get_clean_odometry()[-1].payload.values[2])
            assert -pi <= yaw_est < pi
            assert -pi <= yaw_gt < pi
            yaws_est.append(yaw_est)
            yaws_gt.append(yaw_gt)

        # Must have wrapped from positive (>2.5 rad) to negative (<-2.0 rad)
        assert max(yaws_est) > 2.5 and min(yaws_est) < -2.0
        assert max(yaws_gt) > 2.5 and min(yaws_gt) < -2.0
        assert np.mean(gyro_zs[15:]) > 0.9
        # Wrapped yaw difference stays small throughout
        wrapped_errs = [
            abs((ye - yg + pi) % (2 * pi) - pi)
            for ye, yg in zip(yaws_est, yaws_gt, strict=True)
        ]
        assert max(wrapped_errs) < 0.25
        _record_evidence(
            "t04_rotation_yaw_wrap",
            {
                "max_est_yaw_rad": max(yaws_est),
                "min_est_yaw_rad": min(yaws_est),
                "mean_steady_gyro_z_radps": float(np.mean(gyro_zs[15:])),
                "max_wrapped_yaw_error_rad": float(max(wrapped_errs)),
            },
        )
    finally:
        engine.close()


def test_t05_wheel_slip_physical_qvel_and_ekf_covariance():
    """T05: Encoders read physical qvel (not ctrl), apply 2-5% slip, and propagate PSD EKF covariance."""
    cfg = compose_config(overrides=BASE_PROPRIO_OVERRIDES)
    drive = drive_from_config(cfg)
    engine = MuJoCoEngine()
    try:
        engine.load(cfg)
        obs0 = engine.reset(seed=505)
        odom0 = parse_odometry_payload(_slot_sample(obs0, ODOMETRY_SENSOR_ID).payload)
        assert odom0["pose_covariance"].shape == (3, 3)
        assert odom0["twist_covariance"].shape == (3, 3)
        np.testing.assert_allclose(odom0["pose_covariance"], 0.0, atol=1e-12)

        qvel_vs_cmd_diffs = []
        slip_ratios = []
        pose_cov_traces = [float(np.trace(odom0["pose_covariance"]))]

        for step_idx in range(30):
            res = _step_twist(engine, 0.5, 0.0, 0.0)
            cmd_wheels = np.asarray(
                drive.wheel_speeds(res.limited.robot.velocity), dtype=np.float64
            )
            clean_wheels = np.asarray(
                engine.get_clean_wheel_encoder()[-1].payload.values, dtype=np.float64
            )
            noisy_wheels = np.asarray(
                _slot_sample(res.observation, WHEEL_ENCODER_SENSOR_ID).payload.values,
                dtype=np.float64,
            )
            qvel_vs_cmd_diffs.append(float(np.linalg.norm(clean_wheels - cmd_wheels)))
            if step_idx >= 12 and np.all(np.abs(clean_wheels) > 5.0):
                slip_ratios.append(noisy_wheels / clean_wheels)

            odom = parse_odometry_payload(
                _slot_sample(res.observation, ODOMETRY_SENSOR_ID).payload
            )
            pcov = odom["pose_covariance"]
            tcov = odom["twist_covariance"]
            # Real analytical EKF covariance: symmetric and positive semi-definite
            np.testing.assert_allclose(pcov, pcov.T, atol=1e-12)
            np.testing.assert_allclose(tcov, tcov.T, atol=1e-12)
            assert float(np.min(np.linalg.eigvalsh(pcov))) >= -1e-12
            assert float(np.min(np.linalg.eigvalsh(tcov))) > 0.0
            pose_cov_traces.append(float(np.trace(pcov)))

        # Physical qvel differs from commanded actuator target under real MuJoCo dynamics
        assert max(qvel_vs_cmd_diffs) > 0.1
        # Systematic noisy wheel slip sits inside configured ~2-5% over-reporting band
        mean_ratios = np.mean(slip_ratios, axis=0)
        assert np.all((mean_ratios >= 1.01) & (mean_ratios <= 1.07))
        # Uncertainty grows monotonically along the dead-reckoning trajectory
        assert pose_cov_traces[-1] > pose_cov_traces[1] > pose_cov_traces[0]
        assert all(
            pose_cov_traces[i + 1] >= pose_cov_traces[i] - 1e-12
            for i in range(len(pose_cov_traces) - 1)
        )
        _record_evidence(
            "t05_slip_and_covariance",
            {
                "max_qvel_vs_ctrl_l2_radps": float(max(qvel_vs_cmd_diffs)),
                "mean_noisy_to_clean_wheel_ratios": mean_ratios.tolist(),
                "pose_cov_trace_start": pose_cov_traces[0],
                "pose_cov_trace_end": pose_cov_traces[-1],
                "final_pose_cov_diag": np.diag(pcov).tolist(),
                "final_twist_cov_diag": np.diag(tcov).tolist(),
            },
        )
    finally:
        engine.close()


def _run_multi_segment(overrides: tuple[str, ...], seed: int) -> dict[str, Any]:
    cfg = compose_config(overrides=overrides)
    gt_cfg = load_gt_primitives_config(GT_YAML)
    engine = MuJoCoEngine()
    try:
        engine.load(cfg)
        obs0 = engine.reset(seed=seed)
        odom0 = _slot_sample(obs0, ODOMETRY_SENSOR_ID)
        imu0 = _slot_sample(obs0, IMU_SENSOR_ID)
        enc0 = _slot_sample(obs0, WHEEL_ENCODER_SENSOR_ID)

        est_poses = [parse_odometry_payload(odom0.payload)["pose_est_odom"]]
        gt_poses = [
            np.asarray(engine.get_clean_odometry()[-1].payload.values[:3], dtype=np.float64)
        ]

        d6_0 = build_proprioception_feature(odom0, None, dim=6)
        d16_0 = build_proprioception_feature(
            odom0, None, imu_sample=imu0, encoder_sample=enc0, dim=16
        )
        assert d6_0["vector"].shape == (6,)
        assert d16_0["vector"].shape == (16,)

        prev_odom = odom0
        segments = [
            (25, (0.40, 0.0, 0.0)),   # 1.25 s forward
            (12, (0.0, 0.25, 0.0)),   # 0.60 s strafe left
            (18, (0.25, 0.0, 0.6)),   # 0.90 s curved left turn
            (15, (0.35, -0.10, -0.4)),  # 0.75 s combined holonomic arc
        ]
        last_gt_record = None
        for count, (vx, vy, wz) in segments:
            for _ in range(count):
                res = _step_twist(engine, vx, vy, wz)
                odom_s = _slot_sample(res.observation, ODOMETRY_SENSOR_ID)
                imu_s = _slot_sample(res.observation, IMU_SENSOR_ID)
                enc_s = _slot_sample(res.observation, WHEEL_ENCODER_SENSOR_ID)

                est_poses.append(parse_odometry_payload(odom_s.payload)["pose_est_odom"])
                gt_poses.append(
                    np.asarray(
                        engine.get_clean_odometry()[-1].payload.values[:3],
                        dtype=np.float64,
                    )
                )
                d6 = build_proprioception_feature(odom_s, prev_odom, dim=6)
                d16 = build_proprioception_feature(
                    odom_s, prev_odom, imu_sample=imu_s, encoder_sample=enc_s, dim=16
                )
                assert d6["vector"].shape == (6,)
                assert d16["vector"].shape == (16,)
                assert np.all(np.isfinite(d16["vector"]))
                np.testing.assert_allclose(d16["vector"][:6], d6["vector"], atol=1e-12)
                prev_odom = odom_s

        # Verify extract_gt_tick clean references are populated as available
        last_gt_record = extract_gt_tick(
            engine.get_ground_truth(),
            engine._loaded.collision,
            gt_config=gt_cfg,
            robot_radius_m=float(cfg.robots.radius_m),
            human_radius_m=float(cfg.scenarios.human_profile.radius_m),
            step_result=res,
            clean_imu_samples=engine.get_clean_imu(),
            clean_wheel_encoder_samples=engine.get_clean_wheel_encoder(),
            clean_odometry_refs=engine.get_clean_odometry(),
        )
        metrics = compute_ate_rpe(
            np.asarray(est_poses), np.asarray(gt_poses), rpe_delta_steps=5
        )
        return {
            "metrics": metrics,
            "clean_refs": last_gt_record["sensor_clean_reference"],
        }
    finally:
        engine.close()


def test_t06_odometry_vs_gt_drift_ate_rpe_and_features():
    """T06: Quantify ATE/RPE drift on multi-segment trajectory and verify D=6/D=16 + GT clean refs."""
    noisy = _run_multi_segment(BASE_PROPRIO_OVERRIDES, seed=606)
    ideal = _run_multi_segment(
        (
            *BASE_PROPRIO_OVERRIDES,
            "sensors.imu.noise.enabled=false",
            "sensors.wheel_encoder.noise.enabled=false",
        ),
        seed=606,
    )
    m_noisy = noisy["metrics"]
    m_ideal = ideal["metrics"]

    assert m_noisy["channel"] == "ground_truth_qa_only"
    assert m_noisy["inference_input"] is False
    assert m_noisy["gt_path_length_m"] > 1.0
    # Dead-reckoning drift is measurable and finite, larger with synthetic noise/slip
    assert 0.005 < m_noisy["ate_pos_rmse_m"] < 0.8
    assert m_noisy["ate_pos_rmse_m"] > m_ideal["ate_pos_rmse_m"]
    assert m_noisy["rpe_trans_rmse_m"] > 0.0
    assert m_noisy["rpe_rot_rmse_rad"] >= 0.0

    # GT clean reference registry marks imu, encoder, odometry as available
    for key in ("imu", "encoder", "odometry"):
        assert noisy["clean_refs"][key]["status"] == "available"
        assert noisy["clean_refs"][key]["sample_count"] == 5

    # Feature builder strictly rejects non-SensorObservation inputs
    with pytest.raises(TypeError):
        build_proprioception_feature({"pose": [0, 0, 0]})  # type: ignore[arg-type]

    _record_evidence(
        "t06_ate_rpe_drift",
        {
            "noisy_p22": m_noisy,
            "ideal_physical_only": m_ideal,
        },
    )


def test_t07_reset_and_seed_repeatability():
    """T07: Same seed is bit-exact across resets; different seed changes noisy streams only."""
    cfg = compose_config(overrides=BASE_PROPRIO_OVERRIDES)

    def rollout(seed: int) -> dict[str, Any]:
        engine = MuJoCoEngine()
        try:
            engine.load(cfg)
            obs = engine.reset(seed=seed)
            out = {
                "imu": [obs_s.payload.values for obs_s in [_slot_sample(obs, IMU_SENSOR_ID)]],
                "enc": [
                    obs_s.payload.values
                    for obs_s in [_slot_sample(obs, WHEEL_ENCODER_SENSOR_ID)]
                ],
                "odom": [
                    obs_s.payload.values
                    for obs_s in [_slot_sample(obs, ODOMETRY_SENSOR_ID)]
                ],
                "clean_imu": [c.payload.values for c in engine.get_clean_imu()],
                "clean_enc": [c.payload.values for c in engine.get_clean_wheel_encoder()],
                "clean_odom": [c.payload.values for c in engine.get_clean_odometry()],
            }
            for step in range(15):
                vx = 0.35 if step < 8 else 0.15
                wz = 0.0 if step < 8 else 0.5
                res = _step_twist(engine, vx, 0.05, wz)
                out["imu"].append(_slot_sample(res.observation, IMU_SENSOR_ID).payload.values)
                out["enc"].append(
                    _slot_sample(res.observation, WHEEL_ENCODER_SENSOR_ID).payload.values
                )
                out["odom"].append(
                    _slot_sample(res.observation, ODOMETRY_SENSOR_ID).payload.values
                )
                out["clean_imu"].extend(c.payload.values for c in engine.get_clean_imu())
                out["clean_enc"].extend(
                    c.payload.values for c in engine.get_clean_wheel_encoder()
                )
                out["clean_odom"].extend(
                    c.payload.values for c in engine.get_clean_odometry()
                )
            return out
        finally:
            engine.close()

    run_a = rollout(707)
    run_b = rollout(707)
    run_c = rollout(808)

    # Bit-exact repeatability for same seed
    for key in run_a:
        assert run_a[key] == run_b[key], f"seed 707 mismatch in {key}"

    # Different seed keeps clean physical physics identical, alters stochastic streams
    assert run_a["clean_imu"] == run_c["clean_imu"]
    assert run_a["clean_enc"] == run_c["clean_enc"]
    assert run_a["clean_odom"] == run_c["clean_odom"]
    assert run_a["imu"] != run_c["imu"]
    assert run_a["enc"] != run_c["enc"]
    assert run_a["odom"] != run_c["odom"]
    _record_evidence(
        "t07_repeatability",
        {
            "same_seed_bit_exact": True,
            "different_seed_clean_identical": True,
            "different_seed_noisy_diverges": True,
        },
    )


def test_t08_no_privileged_gt_injection_and_world_pose_invariance():
    """T08: Odometry is invariant to world spawn pose shift/rotation and Observation excludes GT."""
    # Structural invariance proof: shifting and rotating the robot's initial world pose
    # in open corridor space changes GT world pose drastically while keeping sensor-only
    # odometry starting at [0,0,0] and evolving identically from wheel+IMU measurements.
    cfg_a = compose_config(
        overrides=(
            *BASE_PROPRIO_OVERRIDES,
            "scenarios.robot.initial_pose=[-3.0,0.0,0.0]",
            "scenarios.humans=[]",
        )
    )
    cfg_b = compose_config(
        overrides=(
            *BASE_PROPRIO_OVERRIDES,
            "scenarios.robot.initial_pose=[-1.2,0.15,0.65]",
            "scenarios.humans=[]",
        )
    )

    def run_spawn(cfg):
        engine = MuJoCoEngine()
        try:
            engine.load(cfg)
            obs = engine.reset(seed=909)
            bundle = export_policy_observation_bundle(obs)
            assert_policy_input_excludes_gt(bundle)
            assert_policy_input_excludes_gt(obs)
            odom_poses = [
                parse_odometry_payload(
                    _slot_sample(obs, ODOMETRY_SENSOR_ID).payload
                )["pose_est_odom"]
            ]
            gt_world_poses = [
                np.array(
                    [
                        engine.get_ground_truth().robot.pose.x,
                        engine.get_ground_truth().robot.pose.y,
                        engine.get_ground_truth().robot.pose.yaw,
                    ]
                )
            ]
            for _ in range(15):
                res = _step_twist(engine, 0.30, 0.0, 0.25)
                assert_policy_input_excludes_gt(
                    export_policy_observation_bundle(res.observation)
                )
                odom_poses.append(
                    parse_odometry_payload(
                        _slot_sample(res.observation, ODOMETRY_SENSOR_ID).payload
                    )["pose_est_odom"]
                )
                p = res.ground_truth.robot.pose
                gt_world_poses.append(np.array([p.x, p.y, p.yaw]))
            return np.asarray(odom_poses), np.asarray(gt_world_poses)
        finally:
            engine.close()

    odom_a, gt_a = run_spawn(cfg_a)
    odom_b, gt_b = run_spawn(cfg_b)

    # Both start at exact [0, 0, 0] in odom despite >1.8 m & 0.65 rad world offset
    np.testing.assert_allclose(odom_a[0], [0.0, 0.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(odom_b[0], [0.0, 0.0, 0.0], atol=1e-12)
    assert float(np.linalg.norm(gt_a[0, :2] - gt_b[0, :2])) > 1.8
    assert abs(float(gt_a[0, 2] - gt_b[0, 2])) > 0.6

    # Sensor-only odom trajectories match closely across shifted/rotated world spawns
    max_odom_diff_pos = float(np.max(np.linalg.norm(odom_a[:, :2] - odom_b[:, :2], axis=1)))
    max_odom_diff_yaw = float(np.max(np.abs(odom_a[:, 2] - odom_b[:, 2])))
    assert max_odom_diff_pos < 0.02
    assert max_odom_diff_yaw < 0.02

    # Configuration guard: odometry cannot be enabled without wheel_encoder
    with pytest.raises(ConfigurationError, match="wheel_encoder"):
        compose_config(
            overrides=(
                *BASE_PROPRIO_OVERRIDES,
                "sensors.wheel_encoder=null",
                "simulation.observation_sensors=[imu,odometry]",
            )
        )

    _record_evidence(
        "t08_no_gt_injection",
        {
            "world_spawn_offset_m": float(np.linalg.norm(gt_a[0, :2] - gt_b[0, :2])),
            "world_spawn_yaw_offset_rad": abs(float(gt_a[0, 2] - gt_b[0, 2])),
            "max_odom_pos_diff_across_spawns_m": max_odom_diff_pos,
            "max_odom_yaw_diff_across_spawns_rad": max_odom_diff_yaw,
            "odometry_without_encoder_rejected": True,
        },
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


def test_t09_passive_control_regression_and_full_p22_stack(egl):
    """T09: Proprioception sensors are physics-passive and full_p22 runs all 5 P2.2 sensors cleanly."""
    # 1. Passive physics regression: GT trajectory with proprioception_p22 == GT with no sensors
    cfg_no_sensors = compose_config(
        overrides=(
            "worlds=corridor",
            "scenarios=head_on",
            "robots=mecanum_robot",
            "experiments=smoke",
            "simulation.observation_sensors=[]",
        )
    )
    cfg_proprio = compose_config(overrides=BASE_PROPRIO_OVERRIDES)

    def run_gt_only(cfg):
        engine = MuJoCoEngine()
        try:
            engine.load(cfg)
            engine.reset(seed=999)
            poses = []
            for _ in range(15):
                res = _step_twist(engine, 0.35, 0.10, 0.25)
                p = res.ground_truth.robot.pose
                poses.append((p.x, p.y, p.yaw))
            return poses
        finally:
            engine.close()

    assert run_gt_only(cfg_no_sensors) == run_gt_only(cfg_proprio)

    # 2. Full P2.2 5-sensor stack (depth + lidar + imu + wheel_encoder + odometry)
    cfg_full = compose_config(
        overrides=(
            "worlds=corridor",
            "scenarios=head_on",
            "robots=mecanum_robot",
            "experiments=smoke",
            "sensors=full_p22",
            "simulation.observation_sensors=[depth,imu,lidar,odometry,wheel_encoder]",
        )
    )
    engine = MuJoCoEngine()
    try:
        engine.load(cfg_full)
        obs0 = engine.reset(seed=1001)
        meta = engine.get_metadata()
        assert meta.unavailable_sensors == ()
        assert meta.depth_stream is not None
        assert meta.lidar_stream is not None
        assert meta.imu_stream is not None
        assert meta.wheel_encoder_stream is not None
        assert meta.odometry_stream is not None
        # At t=0 depth has 40 ms latency so awaiting_initial_sample; lidar + proprio are valid
        slots0 = {s.sensor_id: s for s in obs0.sensors}
        assert slots0["depth"].status == "missing"
        assert slots0["depth"].reason == "awaiting_initial_sample"
        for sid in ("lidar", "imu", "wheel_encoder", "odometry"):
            assert slots0[sid].status == "valid"

        # After step 1 (t=50 ms >= 40 ms latency), all 5 P2.2 sensors are valid
        res1 = _step_twist(engine, 0.30, 0.0, 0.0)
        slots1 = {s.sensor_id: s for s in res1.observation.sensors}
        for sid in ("depth", "lidar", "imu", "wheel_encoder", "odometry"):
            assert slots1[sid].status == "valid", f"{sid} not valid at tick 1"
        assert slots1["depth"].sample.payload.shape == (128, 160)
        assert slots1["lidar"].sample.payload.shape == (360,)
        assert slots1["imu"].sample.payload.shape == (6,)
        assert slots1["wheel_encoder"].sample.payload.shape == (4,)
        assert slots1["odometry"].sample.payload.shape == (ODOMETRY_PAYLOAD_SIZE,)
        assert slots1["odometry"].sample.frame_id == ODOMETRY_FRAME_ID

        _record_evidence(
            "t09_full_p22_and_regression",
            {
                "passive_physics_bit_exact": True,
                "full_p22_unavailable_sensors": list(meta.unavailable_sensors),
                "full_p22_shapes_tick1": {
                    sid: list(slots1[sid].sample.payload.shape)
                    for sid in ("depth", "lidar", "imu", "wheel_encoder", "odometry")
                },
            },
        )
    finally:
        engine.close()
