"""TASK 09.06 test suite: causal sensor sync, calibration, visibility, tracking & policy view.

Covers Required Tests T01-T08 from ``docs/tasks/dataset/TASK_09_06.md`` and emits
structured verification evidence under ``runs/task_09_06_local/evidence/``.
"""

from __future__ import annotations

import json
from math import cos, hypot, pi, sin
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest
from hydra import compose, initialize_config_dir

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.errors import ContractError
from narrow_nav.core.observations import SensorObservation, SensorPayload
from narrow_nav.core.types import Pose2D, Twist2D
from narrow_nav.dataset.ground_truth import (
    assert_policy_input_excludes_gt,
    extract_gt_tick,
    load_gt_primitives_config,
)
from narrow_nav.dataset.visibility_qa import (
    compute_calibrated_gt_visibility,
    evaluate_tracker_against_gt,
)
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.perception import (
    DEFAULT_DATASET_GRID_DT_NS,
    ActionSubtick,
    CausalSensorSynchronizer,
    PolicyObservationReader,
    SensorHumanTracker,
    SensorSyncSpec,
    SynchronizedFrame,
    TrackerConfig,
    aggregate_action_interval,
    assert_policy_view_clean,
    build_mecanum_calibration,
    compute_pointgoal_and_heading,
    depth_pixel_to_robot_base,
    disabled_human_tracks_output,
    lidar_scan_to_robot_base_xy,
    odom_to_robot_base_xy,
    robot_base_to_depth_pixel,
    robot_base_to_odom_xy,
    world_goal_to_odom_goal,
)
from narrow_nav.simulation.lifecycle import SimulationLifecycle
from narrow_nav.simulation.mujoco.adapter import MuJoCoAdapter
from narrow_nav.simulation.world_builder import build_world

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO_ROOT / "configs"
GT_CFG_PATH = CONFIG_DIR / "dataset" / "gt_primitives_v1.yaml"
EVIDENCE_DIR = REPO_ROOT / "runs" / "task_09_06_local" / "evidence"


def _write_evidence(name: str, payload: dict[str, Any]) -> Path:
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    path = EVIDENCE_DIR / f"{name}.json"
    path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return path


def _compose_full_p22(
    *,
    world: str = "corridor",
    scenario: str = "head_on",
    humans: str = "orca",
    extra_overrides: list[str] | None = None,
) -> Any:
    overrides = [
        f"worlds={world}",
        f"scenarios={scenario}",
        f"humans={humans}",
        "robots=mecanum_robot",
        "sensors=full_p22",
        "simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]",
    ]
    if extra_overrides:
        overrides.extend(extra_overrides)
    with initialize_config_dir(version_base=None, config_dir=str(CONFIG_DIR)):
        return compose(config_name="config", overrides=overrides)


def _scalar_sample(
    sensor_id: str,
    sample_index: int,
    capture_time_ns: int,
    available_time_ns: int,
    value: float,
    *,
    frame_id: str = "robot_base",
    status: str = "valid",
    reason: str | None = None,
) -> SensorObservation:
    if status == "invalid":
        return SensorObservation(
            sensor_id=sensor_id,
            source=f"{sensor_id}_test",
            frame_id=frame_id,
            sample_index=sample_index,
            capture_time_ns=capture_time_ns,
            available_time_ns=available_time_ns,
            status="invalid",
            payload=None,
            reason=reason or "sensor_fault",
        )
    return SensorObservation(
        sensor_id=sensor_id,
        source=f"{sensor_id}_test",
        frame_id=frame_id,
        sample_index=sample_index,
        capture_time_ns=capture_time_ns,
        available_time_ns=available_time_ns,
        status="valid",
        payload=SensorPayload((1,), (float(value),), (True,)),
    )


def _default_sync_specs() -> list[SensorSyncSpec]:
    return [
        SensorSyncSpec("depth", max_age_ns=200_000_000, required=True),
        SensorSyncSpec("lidar", max_age_ns=250_000_000, required=True),
        SensorSyncSpec("imu", max_age_ns=100_000_000, required=True),
        SensorSyncSpec("wheel_encoder", max_age_ns=100_000_000, required=True),
        SensorSyncSpec("odometry", max_age_ns=100_000_000, required=True),
    ]


def test_t01_delayed_frame_at_100ms_not_available_until_future() -> None:
    """T01: Delayed frame (100 ms latency) is strictly excluded until available_time_ns <= t_query."""
    sync = CausalSensorSynchronizer(
        [
            SensorSyncSpec("depth", max_age_ns=250_000_000, required=True),
            SensorSyncSpec("lidar", max_age_ns=250_000_000, required=True),
        ]
    )
    # Depth captured at t=0ms with 100ms transport/processing delay -> available at t=100ms.
    # Second depth captured at t=50ms -> available at t=150ms.
    sync.ingest(_scalar_sample("depth", 0, 0, 100_000_000, 1.0, frame_id="depth_optical"))
    sync.ingest(
        _scalar_sample("depth", 1, 50_000_000, 150_000_000, 2.0, frame_id="depth_optical")
    )
    sync.ingest(_scalar_sample("lidar", 0, 0, 0, 10.0, frame_id="base_scan"))

    # Query at 0ms, 50ms, 99ms: depth MUST be missing (no future peeking / backfill).
    for t_ns in (0, 50_000_000, 99_999_999):
        frame = sync.query(t_ns)
        assert frame.slot("depth").status == "missing"
        assert frame.slot("depth").sample is None
        assert frame.slot("lidar").status == "valid"

    # Query at 100ms and 149ms: sample 0 becomes available; sample 1 still hidden.
    f100 = sync.query(100_000_000)
    assert f100.slot("depth").status == "valid"
    assert f100.sample("depth").sample_index == 0
    assert f100.age_ns("depth") == 100_000_000

    f149 = sync.query(149_999_999)
    assert f149.sample("depth").sample_index == 0

    # Query at 150ms: sample 1 becomes available.
    f150 = sync.query(150_000_000)
    assert f150.sample("depth").sample_index == 1
    assert f150.age_ns("depth") == 100_000_000

    # Direct causal violation guard on SynchronizedFrame.
    future_sample = _scalar_sample("depth", 2, 100_000_000, 200_000_000, 3.0)
    from narrow_nav.core.observations import SensorSlot

    with pytest.raises(ContractError, match="causal violation"):
        SynchronizedFrame(
            query_time_ns=150_000_000,
            slots=(SensorSlot("depth", "valid", future_sample),),
            ages_ns=(("depth", 50_000_000),),
        )

    # Also verify native SimulationLifecycle with depth latency = 100 ms.
    cfg = _compose_full_p22(
        humans="scripted",
        extra_overrides=["sensors.depth.latency_ns=100000000"],
    )
    engine = SimulationLifecycle(MuJoCoAdapter())
    try:
        engine.load(cfg)
        obs0 = engine.reset(seed=90601)
        slots0 = {s.sensor_id: s for s in obs0.sensors}
        assert slots0["depth"].status == "missing"
        assert slots0["lidar"].status == "valid"

        # Step 1 (t=50ms): still < 100ms, depth still missing.
        res1 = engine.step(
            RobotAction("robot", Twist2D(0.0, 0.0, 0.0), obs0.stamp.timestamp)
        )
        slots1 = {s.sensor_id: s for s in res1.observation.sensors}
        assert slots1["depth"].status == "missing"

        # Step 2 (t=100ms): depth capture at t=0ms now available!
        res2 = engine.step(
            RobotAction("robot", Twist2D(0.0, 0.0, 0.0), res1.observation.stamp.timestamp)
        )
        slots2 = {s.sensor_id: s for s in res2.observation.sensors}
        assert slots2["depth"].status == "valid"
        assert slots2["depth"].sample.capture_time_ns == 0
        assert slots2["depth"].sample.available_time_ns == 100_000_000
    finally:
        engine.close()

    _write_evidence(
        "t01_delayed_frame_100ms",
        {
            "test": "T01",
            "status": "PASS",
            "sync_depth_at_0ms": "missing",
            "sync_depth_at_99_999ms": "missing",
            "sync_depth_at_100ms_index": f100.sample("depth").sample_index,
            "sync_depth_at_150ms_index": f150.sample("depth").sample_index,
            "native_depth_100ms_latency_t0_status": slots0["depth"].status,
            "native_depth_100ms_latency_t50ms_status": slots1["depth"].status,
            "native_depth_100ms_latency_t100ms_capture_ns": slots2["depth"].sample.capture_time_ns,
            "native_depth_100ms_latency_t100ms_available_ns": slots2["depth"].sample.available_time_ns,
        },
    )


def test_t02_native_multirate_drop_jitter_and_10hz_alignment() -> None:
    """T02: Native multi-rate preservation, drops, jitter, invalid samples & 10 Hz action aggregation."""
    sync = CausalSensorSynchronizer(_default_sync_specs())

    # Simulate 0..500 ms native streams with realistic jitter and intentional drops:
    # - depth: 20 Hz + 40 ms latency, drop index 3 (t=150 ms), jitter +3 ms at index 4
    for idx in range(11):
        if idx == 3:
            continue
        cap = idx * 50_000_000
        jitter = 3_000_000 if idx == 4 else 0
        avail = cap + 40_000_000 + jitter
        sync.ingest(
            _scalar_sample("depth", idx, cap, avail, float(idx), frame_id="depth_optical")
        )

    # - lidar: 10 Hz, drop index 2 (t=200 ms), jitter +5 ms on index 3 (t=300 ms -> avail 305 ms!)
    for idx in range(6):
        if idx == 2:
            continue
        cap = idx * 100_000_000
        jitter = 5_000_000 if idx == 3 else 0
        sync.ingest(
            _scalar_sample("lidar", idx, cap, cap + jitter, float(idx), frame_id="base_scan")
        )

    # - imu/wheel_encoder/odometry: 100 Hz (0..500 ms = 51 samples), mark imu index 40 invalid!
    for idx in range(51):
        cap = idx * 10_000_000
        if idx == 40:
            sync.ingest(
                _scalar_sample(
                    "imu", idx, cap, cap, 0.0, frame_id="imu_link", status="invalid", reason="imu_crc_error"
                )
            )
        else:
            sync.ingest(_scalar_sample("imu", idx, cap, cap, float(idx), frame_id="imu_link"))
        sync.ingest(_scalar_sample("wheel_encoder", idx, cap, cap, float(idx)))
        sync.ingest(_scalar_sample("odometry", idx, cap, cap, float(idx), frame_id="odom"))

    # Native rates preserved intact before 10 Hz downstream alignment.
    assert len(sync.native_samples("depth")) == 10
    assert len(sync.native_samples("lidar")) == 5
    assert len(sync.native_samples("imu")) == 51
    assert len(sync.native_samples("odometry")) == 51

    grid = sync.align_to_grid(
        start_time_ns=0, end_time_ns=500_000_000, grid_dt_ns=DEFAULT_DATASET_GRID_DT_NS
    )
    assert len(grid) == 6  # 0, 100, 200, 300, 400, 500 ms

    # At t=0 ms: depth (avail 40ms) missing; lidar & 100Hz sensors valid.
    assert grid[0].slot("depth").status == "missing"
    assert grid[0].sample("lidar").sample_index == 0

    # At t=200 ms: lidar index 2 was dropped -> causally holds index 1 (age 100 ms <= 250 ms max_age).
    assert grid[2].slot("lidar").status == "valid"
    assert grid[2].sample("lidar").sample_index == 1
    # Depth index 3 (t=150ms) was dropped -> causally holds index 2 (t=100ms, avail 140ms).
    assert grid[2].sample("depth").sample_index == 2

    # At t=300 ms: lidar index 3 has +5ms jitter (avail 305ms > 300ms) -> CANNOT peek at index 3!
    assert grid[3].sample("lidar").sample_index == 1
    assert grid[3].age_ns("lidar") == 200_000_000

    # At t=400 ms: lidar index 4 is valid; imu index 40 is explicitly invalid!
    assert grid[4].sample("lidar").sample_index == 4
    assert grid[4].slot("imu").status == "invalid"
    assert grid[4].slot("imu").reason == "imu_crc_error"

    # Every valid slot across the entire grid obeys strict causality.
    for frame in grid:
        for slot in frame.slots:
            if slot.sample is not None:
                assert slot.sample.available_time_ns <= frame.query_time_ns

    # Action interval aggregation (50 ms control subticks -> 100 ms dataset grid).
    agg_const = aggregate_action_interval(
        [
            ActionSubtick(0, 50_000_000, 0.4, 0.0, 0.0),
            ActionSubtick(50_000_000, 100_000_000, 0.4, 0.0, 0.0),
        ],
        0,
        100_000_000,
    )
    assert agg_const.is_piecewise_constant is True
    assert agg_const.single_subtick_representation_safe is True
    assert agg_const.mean_twist == pytest.approx((0.4, 0.0, 0.0))

    agg_diff = aggregate_action_interval(
        [
            ActionSubtick(0, 50_000_000, 0.5, 0.0, 0.0),
            ActionSubtick(50_000_000, 100_000_000, 0.1, 0.2, -0.4),
        ],
        0,
        100_000_000,
    )
    assert agg_diff.is_piecewise_constant is False
    assert agg_diff.has_intrainterval_change is True
    assert agg_diff.single_subtick_representation_safe is False
    assert agg_diff.mean_twist == pytest.approx((0.3, 0.1, -0.2))

    # Future action subtick must be rejected.
    with pytest.raises(ContractError, match="future action subtick"):
        aggregate_action_interval(
            [ActionSubtick(100_000_000, 150_000_000, 0.2, 0.0, 0.0)],
            0,
            100_000_000,
        )

    _write_evidence(
        "t02_multirate_drop_jitter_10hz",
        {
            "test": "T02",
            "status": "PASS",
            "native_counts": {
                sid: len(sync.native_samples(sid)) for sid in sync.sensor_ids
            },
            "grid_10hz_frames": len(grid),
            "t200_lidar_dropped_fallback_idx": grid[2].sample("lidar").sample_index,
            "t300_lidar_jitter_no_peek_idx": grid[3].sample("lidar").sample_index,
            "t400_imu_invalid_status": grid[4].slot("imu").status,
            "t400_imu_invalid_reason": grid[4].slot("imu").reason,
            "action_agg_const_safe": agg_const.single_subtick_representation_safe,
            "action_agg_diff_safe": agg_diff.single_subtick_representation_safe,
            "action_agg_diff_mean_twist": list(agg_diff.mean_twist),
        },
    )


def test_t03_stale_expiration_and_clean_queue_reset() -> None:
    """T03: Stale expiration by max_age_ns and clean queue reset across episodes."""
    sync = CausalSensorSynchronizer(
        [SensorSyncSpec("depth", max_age_ns=150_000_000, required=True)]
    )
    sync.ingest(_scalar_sample("depth", 0, 0, 40_000_000, 1.5, frame_id="depth_optical"))

    assert sync.query(100_000_000).slot("depth").status == "valid"
    assert sync.query(150_000_000).slot("depth").status == "valid"
    stale_frame = sync.query(150_000_001)
    assert stale_frame.slot("depth").status == "stale"
    assert stale_frame.slot("depth").reason == "sample_expired"
    assert stale_frame.slot("depth").sample is None

    # Reset clears queue completely; old sample never leaks back.
    sync.reset()
    assert sync.queue_sizes() == {"depth": 0}
    assert sync.query(100_000_000).slot("depth").status == "missing"

    # Native SimulationLifecycle reset queue purity across consecutive episodes.
    cfg = _compose_full_p22(
        humans="scripted",
        extra_overrides=["sensors.depth.latency_ns=100000000"],
    )
    engine = SimulationLifecycle(MuJoCoAdapter())
    try:
        engine.load(cfg)
        obs_ep1 = engine.reset(seed=90603)
        # Step once (t=50ms): ep1 leaves depth sample(index=0, avail=100ms) & sample(index=1, avail=150ms) pending!
        res_ep1 = engine.step(
            RobotAction("robot", Twist2D(0.2, 0.0, 0.0), obs_ep1.stamp.timestamp)
        )
        assert {s.sensor_id: s.status for s in res_ep1.observation.sensors}["depth"] == "missing"

        # Immediately reset into episode 2: pending queue MUST be empty -> depth is missing at t=0 & t=50ms!
        obs_ep2 = engine.reset(seed=90604)
        ep2_t0_depth = {s.sensor_id: s for s in obs_ep2.sensors}["depth"]
        assert ep2_t0_depth.status == "missing"
        res_ep2 = engine.step(
            RobotAction("robot", Twist2D(0.0, 0.0, 0.0), obs_ep2.stamp.timestamp)
        )
        ep2_t50_depth = {s.sensor_id: s for s in res_ep2.observation.sensors}["depth"]
        assert ep2_t50_depth.status == "missing"
    finally:
        engine.close()

    _write_evidence(
        "t03_stale_and_queue_reset",
        {
            "test": "T03",
            "status": "PASS",
            "stale_at_150_000_001_ns": stale_frame.slot("depth").status,
            "stale_reason": stale_frame.slot("depth").reason,
            "queue_after_reset": sync.queue_sizes(),
            "native_ep2_reset_depth_status": ep2_t0_depth.status,
            "native_ep2_tick1_depth_status": ep2_t50_depth.status,
        },
    )


def test_t04_calibration_transforms_projection_and_pointgoal_roundtrip() -> None:
    """T04: Exact calibration extrinsics vs MuJoCo, 3D<->2D projection, and pointgoal/heading."""
    cfg = _compose_full_p22(world="corridor", scenario="head_on", humans="scripted")
    world = build_world(cfg)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
        lidar_height_m=float(cfg.robots.lidar_height_m),
        depth_camera_height_m=float(cfg.robots.depth_camera_height_m),
    )

    # 1. Verify extrinsics match compiled MuJoCo site & camera poses to < 1e-9 m.
    model = mujoco.MjSpec.from_string(
        world.mjcf, assets=dict(world.visual_assets)
    ).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    fp = data.site_xpos[model.site("robot/base_footprint").id]
    mj_scan = data.site_xpos[model.site("robot/base_scan_origin").id] - fp
    mj_imu = data.site_xpos[model.site("robot/imu_link_origin").id] - fp
    mj_cam = data.cam_xpos[model.camera("robot/depth_camera").id] - fp

    err_scan = float(np.linalg.norm(mj_scan - np.array(bundle.base_to_base_scan.translation_m)))
    err_imu = float(np.linalg.norm(mj_imu - np.array(bundle.base_to_imu_link.translation_m)))
    err_cam = float(np.linalg.norm(mj_cam - np.array(bundle.base_to_depth_optical.translation_m)))
    assert err_scan < 1e-9
    assert err_imu < 1e-9
    assert err_cam < 1e-9

    # 2. Exact mathematical round-trip for depth_optical <-> robot_base <-> pixel (u, v, z).
    test_pts_base = np.array(
        [
            [2.0, 0.0, 0.50],
            [3.5, 0.45, 0.90],
            [1.4, -0.35, 0.30],
            [4.2, 0.12, 1.35],
        ],
        dtype=np.float64,
    )
    u, v, z_opt = robot_base_to_depth_pixel(test_pts_base, bundle)
    reconstructed = depth_pixel_to_robot_base(u, v, z_opt, bundle)
    depth_roundtrip_err = float(np.max(np.abs(reconstructed - test_pts_base)))
    assert depth_roundtrip_err < 1e-12

    # 3. Verify live MuJoCo rendered depth frame matches geometric projection of human_01!
    engine = SimulationLifecycle(MuJoCoAdapter())
    try:
        engine.load(cfg)
        obs0 = engine.reset(seed=90604)
        truth0 = engine.get_ground_truth()
        clean_depth0 = engine.get_clean_depth()[-1]
        h_img, w_img = clean_depth0.payload.shape
        d_img = np.asarray(clean_depth0.payload.values, dtype=np.float64).reshape(h_img, w_img)
        d_valid = np.asarray(clean_depth0.payload.valid_mask, dtype=bool).reshape(h_img, w_img)

        # Human_01 in corridor head_on: robot at (-3.0, -0.2, 0), human at (+3.0, +0.2).
        # Non-skinned visual cylinder rendered in depth group 5 has radius 0.8 * 0.25 = 0.20 m.
        human0 = truth0.humans[0]
        r0 = truth0.robot.pose
        dx = human0.pose.x - r0.x
        dy = human0.pose.y - r0.y
        c, s = cos(r0.yaw), sin(r0.yaw)
        hx_base = c * dx + s * dy
        hy_base = -s * dx + c * dy
        r_visual = 0.8 * 0.25
        dist_h = hypot(hx_base, hy_base)
        front_x = hx_base - r_visual * hx_base / dist_h
        front_y = hy_base - r_visual * hy_base / dist_h
        u_h, v_h, z_h = robot_base_to_depth_pixel(
            np.array([front_x, front_y, 0.85], dtype=np.float64), bundle
        )
        ui, vi = round(float(u_h)), round(float(v_h))
        assert 0 <= ui < w_img and 0 <= vi < h_img
        assert d_valid[vi, ui]
        rendered_depth_err_m = abs(float(d_img[vi, ui]) - float(z_h))
        assert rendered_depth_err_m < 0.06

        # Also verify exact pinhole depth on the flat left corridor wall
        # (corridor width_m=2.0 -> y_world=+1.0 m; robot y_world=-0.2 m -> y_base=+1.20 m).
        u_w, v_w, z_w = robot_base_to_depth_pixel(
            np.array([2.5, 1.20, 0.70], dtype=np.float64), bundle
        )
        uwi, vwi = round(float(u_w)), round(float(v_w))
        assert 0 <= uwi < w_img and 0 <= vwi < h_img and d_valid[vwi, uwi]
        wall_depth_err_m = abs(float(d_img[vwi, uwi]) - float(z_w))
        assert wall_depth_err_m < 0.05

        # 4. LiDAR polar -> robot_base XY & SE(2) odom <-> robot_base roundtrip.
        clean_lidar0 = engine.get_clean_lidar()[-1]
        l_pts, l_mask = lidar_scan_to_robot_base_xy(
            np.asarray(clean_lidar0.payload.values, dtype=np.float64),
            np.asarray(clean_lidar0.payload.valid_mask, dtype=bool),
            bundle,
        )
        assert l_pts.shape == (500, 2)
        assert int(np.sum(l_mask)) > 400
        # Ray 0 points straight along +X from base_scan_origin (x=+0.070).
        assert abs(l_pts[0, 0] - (clean_lidar0.payload.values[0] + 0.070)) < 1e-12
        assert abs(l_pts[0, 1]) < 1e-12

        # Odom <-> robot_base roundtrip
        odom_pose = (1.35, -0.42, 0.63)
        pts_xy = np.array([[0.5, 0.2], [2.1, -0.8], [-1.0, 1.5]], dtype=np.float64)
        odom_rt_err = float(
            np.max(
                np.abs(
                    odom_to_robot_base_xy(robot_base_to_odom_xy(pts_xy, odom_pose), odom_pose)
                    - pts_xy
                )
            )
        )
        assert odom_rt_err < 1e-12

        # 5. Observable pointgoal_gps_compass [rho, phi] & heading from obs_odometry ONLY.
        goal_odom = world_goal_to_odom_goal(
            Pose2D(r0.x, r0.y, r0.yaw), (world.scene.robot.goal.x, world.scene.robot.goal.y)
        )
        odom_slot = {sl.sensor_id: sl for sl in obs0.sensors}["odometry"]
        nav_ctx = compute_pointgoal_and_heading(odom_slot.sample, goal_odom)
        rho, phi = nav_ctx["pointgoal_gps_compass"]
        expected_rho = hypot(world.scene.robot.goal.x - r0.x, world.scene.robot.goal.y - r0.y)
        assert abs(rho - expected_rho) < 1e-4
        assert abs(phi) < 1e-4
        assert abs(nav_ctx["heading_rad"]) < 1e-4
    finally:
        engine.close()

    _write_evidence(
        "t04_calibration_projection_roundtrip",
        {
            "test": "T04",
            "status": "PASS",
            "extrinsic_err_scan_m": err_scan,
            "extrinsic_err_imu_m": err_imu,
            "extrinsic_err_cam_m": err_cam,
            "depth_3d_2d_roundtrip_max_err_m": depth_roundtrip_err,
            "live_mujoco_depth_projection_pixel": [ui, vi],
            "live_mujoco_depth_projected_z_m": float(z_h),
            "live_mujoco_depth_rendered_z_m": float(d_img[vi, ui]),
            "live_mujoco_depth_projection_err_m": rendered_depth_err_m,
            "live_mujoco_wall_depth_projection_err_m": wall_depth_err_m,
            "odom_se2_roundtrip_max_err_m": odom_rt_err,
            "pointgoal_reset_rho_m": rho,
            "pointgoal_reset_phi_rad": phi,
            "heading_reset_rad": nav_ctx["heading_rad"],
        },
    )


def test_t05_calibrated_visibility_occlusion_independent_of_valid_mask() -> None:
    """T05: Calibrated depth/lidar visibility reflects FOV & wall/human occlusion independently of valid_mask."""
    gt_cfg = load_gt_primitives_config(GT_CFG_PATH)

    # Case A: Blind corner — human behind 90-degree corner wall (valid=True, depth=False, lidar=False).
    cfg_bc = _compose_full_p22(world="blind_corner", scenario="blind_corner", humans="scripted")
    world_bc = build_world(cfg_bc)
    bundle_bc = build_mecanum_calibration(
        depth_config=world_bc.depth_camera,
        lidar_config=world_bc.lidar,
        imu_config=world_bc.imu,
        wheel_encoder_config=world_bc.wheel_encoder,
        odometry_config=world_bc.odometry,
    )
    engine_bc = SimulationLifecycle(MuJoCoAdapter())
    try:
        engine_bc.load(cfg_bc)
        engine_bc.reset(seed=90605)
        truth_bc = engine_bc.get_ground_truth()
        gt_rec_bc = extract_gt_tick(
            truth_bc,
            world_bc.scene.collision,
            gt_config=gt_cfg,
            robot_radius_m=world_bc.scene.robot.radius_m,
            human_radius_m=float(cfg_bc.scenarios.human_profile.radius_m),
            clean_depth_frames=engine_bc.get_clean_depth(),
            clean_lidar_scans=engine_bc.get_clean_lidar(),
            sensor_calibration=bundle_bc,
        )
        valid_bc = gt_rec_bc["humans"]["human_valid_mask"]
        vis_bc = gt_rec_bc["visibility"]
        assert vis_bc["visibility_status"] == "calibrated_multi_sensor_visibility"
        assert bool(valid_bc[0]) is True
        assert bool(vis_bc["depth_visibility_mask"][0]) is False
        assert bool(vis_bc["lidar_visibility_mask"][0]) is False
        assert bool(vis_bc["human_visibility_mask"][0]) is False
        assert vis_bc["lidar_reasons"][0] == "occluded_by_wall"
    finally:
        engine_bc.close()

    # Case B: Straight corridor head-on — human in front (both visible) vs robot facing away (lidar only!).
    cfg_cor = _compose_full_p22(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=["scenarios.humans.0.initial_pose=[0.5,0.1,-3.14159265]"],
    )
    world_cor = build_world(cfg_cor)
    bundle_cor = build_mecanum_calibration(
        depth_config=world_cor.depth_camera,
        lidar_config=world_cor.lidar,
    )
    engine_cor = SimulationLifecycle(MuJoCoAdapter())
    try:
        engine_cor.load(cfg_cor)
        engine_cor.reset(seed=90606)
        truth_front = engine_cor.get_ground_truth()
        vis_front = compute_calibrated_gt_visibility(
            world_cor.scene.collision,
            truth_front,
            bundle_cor,
            n_max=6,
            human_radius_m=0.25,
            clean_depth=engine_cor.get_clean_depth()[-1],
            clean_lidar=engine_cor.get_clean_lidar()[-1],
        )
        assert bool(vis_front["depth_visibility_mask"][0]) is True
        assert bool(vis_front["lidar_visibility_mask"][0]) is True
        assert bool(vis_front["human_visibility_mask"][0]) is True
        assert vis_front["visibility_reasons"][0] == "visible_depth_and_lidar"

        # Now test robot facing AWAY (yaw = -pi): Depth outside_fov, 360-deg LiDAR still visible!
        from dataclasses import replace

        truth_behind = replace(
            truth_front,
            robot=replace(
                truth_front.robot,
                pose=Pose2D(truth_front.robot.pose.x, truth_front.robot.pose.y, -pi),
            ),
        )
        vis_behind = compute_calibrated_gt_visibility(
            world_cor.scene.collision,
            truth_behind,
            bundle_cor,
            n_max=6,
            human_radius_m=0.25,
        )
        assert bool(vis_behind["depth_visibility_mask"][0]) is False
        assert vis_behind["depth_reasons"][0] == "outside_fov"
        assert bool(vis_behind["lidar_visibility_mask"][0]) is True
        assert bool(vis_behind["human_visibility_mask"][0]) is True
        assert vis_behind["visibility_reasons"][0] == "visible_lidar_only"

        # Case C: Inter-human occlusion — human_02 directly behind human_01 along +X line of sight.
        h1 = truth_front.humans[0]
        h2 = replace(
            h1,
            entity_id="human_02",
            pose=Pose2D(h1.pose.x + 1.2, h1.pose.y, h1.pose.yaw),
        )
        truth_two = replace(truth_front, humans=(h1, h2))
        vis_two = compute_calibrated_gt_visibility(
            world_cor.scene.collision,
            truth_two,
            bundle_cor,
            n_max=6,
            human_radius_m=0.25,
        )
        assert bool(vis_two["human_visibility_mask"][0]) is True
        assert bool(vis_two["human_visibility_mask"][1]) is False
        assert vis_two["lidar_reasons"][1] == "occluded_by_human"
    finally:
        engine_cor.close()

    _write_evidence(
        "t05_visibility_occlusion_independence",
        {
            "test": "T05",
            "status": "PASS",
            "blind_corner": {
                "human_valid_mask_0": bool(valid_bc[0]),
                "depth_visible_0": bool(vis_bc["depth_visibility_mask"][0]),
                "lidar_visible_0": bool(vis_bc["lidar_visibility_mask"][0]),
                "combined_visible_0": bool(vis_bc["human_visibility_mask"][0]),
                "lidar_reason_0": vis_bc["lidar_reasons"][0],
                "depth_reason_0": vis_bc["depth_reasons"][0],
            },
            "corridor_in_front": {
                "depth_visible_0": bool(vis_front["depth_visibility_mask"][0]),
                "lidar_visible_0": bool(vis_front["lidar_visibility_mask"][0]),
                "combined_reason_0": vis_front["visibility_reasons"][0],
            },
            "corridor_behind_robot": {
                "depth_visible_0": bool(vis_behind["depth_visibility_mask"][0]),
                "depth_reason_0": vis_behind["depth_reasons"][0],
                "lidar_visible_0": bool(vis_behind["lidar_visibility_mask"][0]),
                "combined_reason_0": vis_behind["visibility_reasons"][0],
            },
            "inter_human_occlusion": {
                "front_human_visible": bool(vis_two["human_visibility_mask"][0]),
                "rear_human_visible": bool(vis_two["human_visibility_mask"][1]),
                "rear_human_lidar_reason": vis_two["lidar_reasons"][1],
            },
        },
    )


def test_t06_sensor_only_tracker_accuracy_recall_occlusion_and_id_switches() -> None:
    """T06: Onboard sensor-only tracker position error, recall, ID switches, occlusion loss, and disabled profile."""
    # Scenario 1: Head-on corridor with an active ORCA human and clean full_p22 sensors.
    cfg = _compose_full_p22(
        world="corridor",
        scenario="head_on",
        humans="orca",
        extra_overrides=["scenarios.humans.0.initial_pose=[1.5,0.2,-3.14159265]"],
    )
    world = build_world(cfg)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
    )
    sync = CausalSensorSynchronizer(_default_sync_specs())
    tracker = SensorHumanTracker(bundle, TrackerConfig(enabled=True, min_confirm_hits=2))

    engine = SimulationLifecycle(
        MuJoCoAdapter(human_motion_enabled=True),
        human_backend=create_human_backend("orca"),
    )
    track_outputs = []
    truth_seq = []
    vis_seq = []
    try:
        engine.load(cfg)
        obs = engine.reset(seed=90606)
        sync.ingest_observation(obs)
        # Step 40 ticks (2.0 s @ 20 Hz), evaluate tracker causally on 10 Hz grid ticks!
        for tick in range(41):
            t_ns = obs.stamp.timestamp.time_ns
            if tick % 2 == 0:
                frame = sync.query(t_ns)
                trk_out = tracker.update(frame)
                truth = engine.get_ground_truth()
                vis = compute_calibrated_gt_visibility(
                    world.scene.collision,
                    truth,
                    bundle,
                    n_max=6,
                    human_radius_m=float(cfg.scenarios.human_profile.radius_m),
                    clean_depth=engine.get_clean_depth()[-1] if engine.get_clean_depth() else None,
                    clean_lidar=engine.get_clean_lidar()[-1] if engine.get_clean_lidar() else None,
                )
                track_outputs.append(trk_out)
                truth_seq.append(truth)
                vis_seq.append(vis["human_visibility_mask"])
            if tick < 40:
                res = engine.step(
                    RobotAction("robot", Twist2D(0.15, 0.0, 0.0), obs.stamp.timestamp)
                )
                obs = res.observation
                sync.ingest_samples(res.sensor_samples)
                if res.terminated or res.truncated:
                    break
    finally:
        engine.close()

    qa_head_on = evaluate_tracker_against_gt(
        track_outputs, truth_seq, gt_visibility_masks=vis_seq
    )
    assert qa_head_on["channel"] == "ground_truth_qa_only"
    assert qa_head_on["inference_input"] is False
    assert qa_head_on["matched_pairs"] >= 10
    assert qa_head_on["position_rmse_m"] is not None
    assert qa_head_on["position_rmse_m"] <= 0.22
    assert qa_head_on["recall_visible"] is not None
    assert qa_head_on["recall_visible"] >= 0.75
    assert qa_head_on["precision"] is not None
    assert qa_head_on["precision"] >= 0.85
    assert qa_head_on["id_switches"] == 0

    # Scenario 2: Blind corner occlusion — human hidden behind wall -> ZERO phantom visible tracks!
    cfg_bc = _compose_full_p22(world="blind_corner", scenario="blind_corner", humans="scripted")
    world_bc = build_world(cfg_bc)
    bundle_bc = build_mecanum_calibration(
        depth_config=world_bc.depth_camera,
        lidar_config=world_bc.lidar,
        imu_config=world_bc.imu,
        wheel_encoder_config=world_bc.wheel_encoder,
        odometry_config=world_bc.odometry,
    )
    sync_bc = CausalSensorSynchronizer(_default_sync_specs())
    tracker_bc = SensorHumanTracker(bundle_bc, TrackerConfig(enabled=True, min_confirm_hits=2))
    engine_bc = SimulationLifecycle(MuJoCoAdapter())
    bc_tracks = []
    bc_truths = []
    bc_vis = []
    try:
        engine_bc.load(cfg_bc)
        obs_bc = engine_bc.reset(seed=90607)
        sync_bc.ingest_observation(obs_bc)
        for tick in range(11):
            if tick % 2 == 0:
                fr = sync_bc.query(obs_bc.stamp.timestamp.time_ns)
                bc_tracks.append(tracker_bc.update(fr))
                tr = engine_bc.get_ground_truth()
                bc_truths.append(tr)
                bc_vis.append(
                    compute_calibrated_gt_visibility(
                        world_bc.scene.collision, tr, bundle_bc, n_max=6
                    )["human_visibility_mask"]
                )
            if tick < 10:
                res_bc = engine_bc.step(
                    RobotAction("robot", Twist2D(0.0, 0.0, 0.0), obs_bc.stamp.timestamp)
                )
                obs_bc = res_bc.observation
                sync_bc.ingest_samples(res_bc.sensor_samples)
    finally:
        engine_bc.close()

    qa_occluded = evaluate_tracker_against_gt(
        bc_tracks, bc_truths, gt_visibility_masks=bc_vis
    )
    assert qa_occluded["occluded_gt_instances"] == len(bc_truths)
    assert qa_occluded["occluded_false_visible_tracks"] == 0
    assert qa_occluded["matched_pairs"] == 0
    assert all(output.num_raw_detections == 0 for output in bc_tracks)
    assert qa_occluded["total_active_tracks"] == 0

    # Scenario 2b: Occlusion track coast -> track loss lifecycle (when detections disappear behind wall).
    # Feed last head-on visible tracker state with blind-corner (no visible human) scans for 6 ticks.
    lost_before = track_outputs[-1].cumulative_tracks_lost
    coast_flags = []
    final_active = None
    last_t = track_outputs[-1].timestamp_ns
    for k in range(1, 8):
        # Reuse a clean blind-corner frame shifted forward in timestamp so tracker sees no human.
        bc_lidar = bc_tracks[-1].source_capture_times_ns
        _ = bc_lidar
        src_sync = sync_bc.query(bc_tracks[-1].timestamp_ns)
        shifted_slots = []
        from narrow_nav.core.observations import SensorSlot

        for sl in src_sync.slots:
            if sl.sample is not None:
                from dataclasses import replace as dc_replace

                s_new = dc_replace(
                    sl.sample,
                    sample_index=1000 + k,
                    capture_time_ns=last_t + k * 100_000_000,
                    available_time_ns=last_t + k * 100_000_000,
                )
                shifted_slots.append(SensorSlot(sl.sensor_id, "valid", s_new))
            else:
                shifted_slots.append(sl)
        occ_frame = SynchronizedFrame(
            query_time_ns=last_t + k * 100_000_000,
            slots=tuple(shifted_slots),
            ages_ns=tuple((sl.sensor_id, 0) for sl in shifted_slots),
        )
        out_k = tracker.update(occ_frame)
        if np.any(out_k.valid_mask):
            first_slot = int(np.flatnonzero(out_k.valid_mask)[0])
            coast_flags.append(bool(out_k.tracks[first_slot, 5] > 0.5))
        final_active = int(np.sum(out_k.valid_mask))
    assert coast_flags and all(flag is False for flag in coast_flags)
    assert final_active == 0
    assert out_k.cumulative_tracks_lost == lost_before + 1

    # Scenario 3: Disabled tracker profile publishes explicit disabled mask/status.
    disabled_out = disabled_human_tracks_output(100_000_000, n_max=6)
    assert disabled_out.status == "disabled_in_profile"
    assert disabled_out.reason == "human_tracking_disabled_in_profile"
    assert not np.any(disabled_out.valid_mask)
    assert disabled_out.tracks.shape == (6, 6)

    _write_evidence(
        "t06_sensor_only_tracker_qa",
        {
            "test": "T06",
            "status": "PASS",
            "head_on_qa": qa_head_on,
            "blind_corner_occlusion_qa": qa_occluded,
            "occlusion_coast_and_drop": {
                "coasting_visibility_flags": coast_flags,
                "final_active_tracks_after_occlusion": final_active,
                "tracks_lost_increment": out_k.cumulative_tracks_lost - lost_before,
            },
            "disabled_profile": disabled_out.to_summary_dict(),
        },
    )


def test_t07_policy_view_no_future_and_no_gt_leakage() -> None:
    """T07: PolicyObservationReader/View enforces zero GT, zero out-of-FOV, and zero future leakage."""
    cfg = _compose_full_p22(world="blind_corner", scenario="blind_corner", humans="scripted")
    world = build_world(cfg)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
    )
    sync = CausalSensorSynchronizer(_default_sync_specs())
    tracker = SensorHumanTracker(bundle, TrackerConfig(enabled=True, min_confirm_hits=2))
    reader = PolicyObservationReader(
        episode_id="ep_t07",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync,
        calibration=bundle,
        tracker=tracker,
    )

    engine = SimulationLifecycle(MuJoCoAdapter())
    try:
        engine.load(cfg)
        obs0 = engine.reset(seed=90608)
        sync.ingest_observation(obs0)
        view0 = reader.build_view(obs0.stamp.timestamp.time_ns, tick=0)

        # Clean policy metadata passes both perception and GT anti-leakage checks.
        meta0 = view0.to_metadata_dict()
        assert_policy_view_clean(view0)
        assert_policy_view_clean(meta0)
        assert_policy_input_excludes_gt(meta0)

        # Hidden human behind blind corner does NOT leak into policy human_tracks.
        assert int(np.sum(view0.human_tracks.valid_mask)) == 0
        assert view0.pointgoal_status == "valid"
        assert view0.heading_status == "valid"

        # Injecting GT / clean / visibility / privileged keys MUST fail closed.
        for forbidden_key in (
            "gt_robot_pose_world",
            "gt_human_state",
            "human_valid_mask",
            "human_visibility_mask",
            "reaction_class_gt",
            "clean_depth",
            "privileged_gt_proxy",
        ):
            with pytest.raises(ContractError, match="leaked forbidden key"):
                assert_policy_view_clean({forbidden_key: [1, 2, 3]})

        # Injecting native GroundTruthState or CleanDepthFrame object MUST fail closed.
        with pytest.raises(ContractError, match="leaked forbidden privileged object"):
            assert_policy_view_clean({"hidden": engine.get_ground_truth()})
        with pytest.raises(ContractError, match="leaked forbidden privileged object"):
            assert_policy_view_clean({"hidden": engine.get_clean_depth()[0]})

        # Future action passed into build_view MUST fail closed.
        with pytest.raises(ContractError, match="future action"):
            reader.build_view(
                0,
                tick=0,
                past_actions=(ActionSubtick(50_000_000, 100_000_000, 0.2, 0.0, 0.0),),
            )

        # Future sensor sample inside static check MUST fail closed.
        future_obs = _scalar_sample("lidar", 99, 50_000_000, 100_000_000, 1.0)
        with pytest.raises(ContractError, match="leaked future SensorObservation"):
            assert_policy_view_clean({"sample": future_obs}, query_time_ns=50_000_000)

        # Reader built with static_map containing forbidden key MUST fail closed.
        with pytest.raises(ContractError, match="leaked forbidden key"):
            PolicyObservationReader(
                episode_id="ep_bad",
                mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
                mission_goal_world_xy=(3.0, 0.0),
                synchronizer=sync,
                calibration=bundle,
                static_map={"gt_human_state": [[1.0, 2.0, 0.0, 0.0]]},
            )
    finally:
        engine.close()

    _write_evidence(
        "t07_policy_boundary_anti_leakage",
        {
            "test": "T07",
            "status": "PASS",
            "view0_pointgoal_status": view0.pointgoal_status,
            "view0_heading_status": view0.heading_status,
            "view0_active_tracks_on_blind_corner": int(np.sum(view0.human_tracks.valid_mask)),
            "forbidden_keys_blocked": 7,
            "privileged_objects_blocked": ["GroundTruthState", "CleanDepthFrame"],
            "future_action_and_sample_blocked": True,
        },
    )


def test_t08_closed_loop_sensor_publication_native_mujoco() -> None:
    """T08: Closed-loop native MuJoCo episode driven solely by PolicyObservationView."""
    cfg = _compose_full_p22(
        world="corridor",
        scenario="head_on",
        humans="orca",
        extra_overrides=["scenarios.humans.0.initial_pose=[2.0,0.25,-3.14159265]"],
    )
    world = build_world(cfg)
    gt_cfg = load_gt_primitives_config(GT_CFG_PATH)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
    )
    sync = CausalSensorSynchronizer(_default_sync_specs())
    tracker = SensorHumanTracker(bundle, TrackerConfig(enabled=True, min_confirm_hits=2))
    reader = PolicyObservationReader(
        episode_id="ep_t08_closed_loop",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync,
        calibration=bundle,
        tracker=tracker,
    )

    engine = SimulationLifecycle(
        MuJoCoAdapter(human_motion_enabled=True),
        human_backend=create_human_backend("orca"),
    )
    past_actions: list[ActionSubtick] = []
    gt_records = []
    track_seq = []
    truth_seq = []
    vis_seq = []
    n_ticks = 40  # 2.0 s @ 20 Hz control
    try:
        engine.load(cfg)
        obs = engine.reset(seed=90609)
        sync.ingest_observation(obs)

        for tick in range(n_ticks):
            t_ns = obs.stamp.timestamp.time_ns
            view = reader.build_view(t_ns, tick=tick, past_actions=past_actions)
            assert_policy_view_clean(view)

            # Sensor-only reactive policy (NEVER reads GroundTruthState!):
            # Drive gently toward pointgoal while steering slightly right (-Y) if a tracked
            # human appears ahead on the left (+Y).
            vx_cmd = 0.25
            vy_cmd = 0.0
            wz_cmd = 0.0
            if view.pointgoal_gps_compass is not None:
                rho, phi = view.pointgoal_gps_compass
                vx_cmd = float(np.clip(0.35 * min(1.0, rho), 0.0, 0.35))
                wz_cmd = float(np.clip(0.6 * phi, -0.4, 0.4))
            active_slots = np.flatnonzero(view.human_tracks.valid_mask)
            for s_idx in active_slots:
                hx, hy = float(view.human_tracks.tracks[s_idx, 0]), float(
                    view.human_tracks.tracks[s_idx, 1]
                )
                if 0.0 < hx < 2.2 and abs(hy) < 0.7:
                    vy_cmd = -0.15 if hy >= 0.0 else 0.15

            action = RobotAction(
                "robot", Twist2D(vx_cmd, vy_cmd, wz_cmd), obs.stamp.timestamp
            )
            res = engine.step(action)
            end_ns = res.observation.stamp.timestamp.time_ns
            past_actions.append(
                ActionSubtick(
                    t_ns,
                    end_ns,
                    res.limited.robot.velocity.linear_x,
                    res.limited.robot.velocity.linear_y,
                    res.limited.robot.velocity.angular_z,
                )
            )
            sync.ingest_samples(res.sensor_samples)

            # Offline GT record & tracker QA on 10 Hz ticks (strictly separate channel!).
            if (tick + 1) % 2 == 0:
                grid_view = reader.build_view(
                    end_ns, tick=tick + 1, past_actions=past_actions
                )
                gt_rec = extract_gt_tick(
                    res.ground_truth,
                    world.scene.collision,
                    gt_config=gt_cfg,
                    robot_radius_m=world.scene.robot.radius_m,
                    human_radius_m=float(cfg.scenarios.human_profile.radius_m),
                    step_result=res,
                    clean_depth_frames=engine.get_clean_depth(),
                    clean_lidar_scans=engine.get_clean_lidar(),
                    clean_imu_samples=engine.get_clean_imu(),
                    clean_wheel_encoder_samples=engine.get_clean_wheel_encoder(),
                    clean_odometry_refs=engine.get_clean_odometry(),
                    sensor_calibration=bundle,
                )
                gt_records.append(gt_rec)
                track_seq.append(grid_view.human_tracks)
                truth_seq.append(res.ground_truth)
                vis_seq.append(gt_rec["visibility"]["human_visibility_mask"])

            obs = res.observation
            if res.terminated or res.truncated:
                break
    finally:
        engine.close()

    end_time_ns = past_actions[-1].end_time_ns
    grid_10hz = sync.align_to_grid(
        start_time_ns=0, end_time_ns=end_time_ns, grid_dt_ns=DEFAULT_DATASET_GRID_DT_NS
    )
    # 2.0 s @ 10 Hz -> 21 grid observations (matching P3 history window length!).
    assert len(grid_10hz) == 21
    # Native rates preserved: depth ~20Hz (minus 40ms lag on final capture), lidar 10Hz, imu/enc/odom 100Hz.
    assert len(sync.native_samples("depth")) >= 40
    assert len(sync.native_samples("lidar")) == 21
    assert len(sync.native_samples("imu")) == 201
    assert len(sync.native_samples("wheel_encoder")) == 201
    assert len(sync.native_samples("odometry")) == 201

    # Aggregate 50ms actions onto all 20 100ms intervals!
    interval_aggs = [
        aggregate_action_interval(
            [a for a in past_actions if a.start_time_ns < (k + 1) * DEFAULT_DATASET_GRID_DT_NS],
            k * DEFAULT_DATASET_GRID_DT_NS,
            (k + 1) * DEFAULT_DATASET_GRID_DT_NS,
        )
        for k in range(20)
    ]
    assert len(interval_aggs) == 20
    assert all(agg.coverage_fraction == pytest.approx(1.0) for agg in interval_aggs)
    assert all(len(agg.subtick_twists) == 2 for agg in interval_aggs)

    qa_closed_loop = evaluate_tracker_against_gt(
        track_seq, truth_seq, gt_visibility_masks=vis_seq
    )
    assert qa_closed_loop["matched_pairs"] >= 10
    assert qa_closed_loop["position_rmse_m"] is not None
    assert qa_closed_loop["position_rmse_m"] <= 0.25
    assert all(
        rec["visibility"]["visibility_status"] == "calibrated_multi_sensor_visibility"
        for rec in gt_records
    )

    _write_evidence(
        "t08_closed_loop_native",
        {
            "test": "T08",
            "status": "PASS",
            "control_ticks_executed": len(past_actions),
            "end_time_ns": end_time_ns,
            "grid_10hz_observations": len(grid_10hz),
            "grid_10hz_action_intervals": len(interval_aggs),
            "native_sample_counts": {
                sid: len(sync.native_samples(sid)) for sid in sync.sensor_ids
            },
            "intervals_with_intrainterval_action_change": sum(
                1 for agg in interval_aggs if agg.has_intrainterval_change
            ),
            "closed_loop_tracker_qa": qa_closed_loop,
        },
    )
