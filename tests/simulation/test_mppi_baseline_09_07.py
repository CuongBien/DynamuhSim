"""TASK 09.07 test suite: Fair no-WM Mecanum MPPI baseline & physical interaction fixtures.

Covers all Required Tests T01-T10 from ``docs/tasks/dataset/TASK_09_07.md`` on native
MuJoCo with causal ``full_p22`` sensors (or LiDAR+Odometry where Depth is not required
for speed), active ORCA humans, ``PolicyObservationReader``, and ``MPPIBaselineController``.
Emits structured verification evidence and native traces to ``runs/task_09_07_local/evidence/``.
"""

from __future__ import annotations

import json
from dataclasses import replace
from math import cos, hypot, sin
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from hydra import compose, initialize_config_dir

from narrow_nav.core.errors import ContractError
from narrow_nav.core.types import Pose2D, Twist2D
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.navigation import (
    MPPIBaselineConfig,
    MPPIBaselineController,
    load_mppi_baseline_config,
    rollout_mecanum_odom,
)
from narrow_nav.perception import (
    ActionSubtick,
    CausalSensorSynchronizer,
    PolicyObservationReader,
    SensorHumanTracker,
    SensorSyncSpec,
    TrackerConfig,
    assert_policy_view_clean,
    build_mecanum_calibration,
)
from narrow_nav.simulation.lifecycle import SimulationLifecycle
from narrow_nav.simulation.mujoco.adapter import MuJoCoAdapter
from narrow_nav.simulation.world_builder import build_world

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO_ROOT / "configs"
MPPI_CFG_PATH = CONFIG_DIR / "navigation" / "mppi_baseline_v1.yaml"
EVIDENCE_DIR = REPO_ROOT / "runs" / "task_09_07_local" / "evidence"


def _write_evidence(name: str, payload: dict[str, Any]) -> Path:
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    path = EVIDENCE_DIR / f"{name}.json"
    path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return path


def _compose_nav_config(
    *,
    world: str = "corridor",
    scenario: str = "head_on",
    humans: str = "orca",
    include_depth: bool = True,
    duration_ns: int = 30_000_000_000,
    goal_tolerance_m: float = 0.33154018,
    extra_overrides: list[str] | None = None,
) -> Any:
    sensors_list = (
        "[depth,lidar,imu,wheel_encoder,odometry]"
        if include_depth
        else "[lidar,imu,wheel_encoder,odometry]"
    )
    overrides = [
        f"worlds={world}",
        f"scenarios={scenario}",
        f"humans={humans}",
        "robots=mecanum_robot",
        "sensors=full_p22",
        f"simulation.observation_sensors={sensors_list}",
        "simulation.human_visuals=proxy",
        f"experiments.duration_ns={duration_ns}",
        f"experiments.goal_tolerance_m={goal_tolerance_m}",
        "experiments.terminate_on_contact=true",
    ]
    if not include_depth:
        overrides.append("sensors.depth=null")
    if extra_overrides:
        overrides.extend(extra_overrides)
    with initialize_config_dir(version_base=None, config_dir=str(CONFIG_DIR)):
        return compose(config_name="config", overrides=overrides)


def _sync_specs(*, include_depth: bool) -> list[SensorSyncSpec]:
    specs = [
        SensorSyncSpec("lidar", max_age_ns=250_000_000, required=True),
        SensorSyncSpec("imu", max_age_ns=100_000_000, required=True),
        SensorSyncSpec("wheel_encoder", max_age_ns=100_000_000, required=True),
        SensorSyncSpec("odometry", max_age_ns=100_000_000, required=True),
    ]
    if include_depth:
        specs.insert(0, SensorSyncSpec("depth", max_age_ns=200_000_000, required=False))
    return specs


def _run_mppi_episode(
    cfg: Any,
    *,
    episode_id: str,
    seed: int,
    mppi_seed: int,
    human_backend_id: str | None = "orca",
    mppi_cfg: MPPIBaselineConfig | None = None,
    max_ticks: int = 400,
    include_depth: bool = True,
    use_static_map: bool = True,
    record_trace: bool = False,
) -> dict[str, Any]:
    """Run a closed-loop native MuJoCo episode driven purely by MPPIBaselineController."""
    world = build_world(cfg)
    config = mppi_cfg if mppi_cfg is not None else load_mppi_baseline_config(MPPI_CFG_PATH)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
        lidar_height_m=float(cfg.robots.lidar_height_m),
        depth_camera_height_m=float(cfg.robots.depth_camera_height_m),
    )
    # 1 s retention (88a19f9f, bit-identical closed loop): bounded memory in the test session.
    sync = CausalSensorSynchronizer(_sync_specs(include_depth=include_depth), retention_ns=1_000_000_000)
    tracker = SensorHumanTracker(
        bundle,
        TrackerConfig(
            enabled=True,
            use_depth_fusion=include_depth,
            min_confirm_hits=2,
        ),
    )
    reader = PolicyObservationReader(
        episode_id=episode_id,
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync,
        calibration=bundle,
        tracker=tracker,
    )
    controller = MPPIBaselineController(config, bundle)
    controller.reset(
        episode_id=episode_id,
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        seed=mppi_seed,
        static_collision=world.scene.collision if use_static_map else None,
    )

    backend = (
        create_human_backend(human_backend_id) if human_backend_id is not None else None
    )
    engine = SimulationLifecycle(
        MuJoCoAdapter(human_motion_enabled=human_backend_id is not None),
        human_backend=backend,
    )

    past_actions: list[ActionSubtick] = []
    planning_times_ms: list[float] = []
    cmd_vx_list: list[float] = []
    cmd_vy_list: list[float] = []
    cmd_wz_list: list[float] = []
    req_vx_list: list[float] = []
    override_reasons: list[str] = []
    statuses: list[str] = []
    trace_samples: list[dict[str, Any]] = []
    robot_xs: list[float] = []
    robot_ys: list[float] = []
    human_xs: list[float] = []
    odom_errs_m: list[float] = []
    min_wall_clear = float("inf")
    min_human_clear = float("inf")
    total_contacts = 0
    end_reason = None
    final_goal_dist_m = float("inf")
    x0, y0, yaw0 = (
        world.scene.robot.pose.x,
        world.scene.robot.pose.y,
        world.scene.robot.pose.yaw,
    )
    c0, s0 = cos(yaw0), sin(yaw0)

    try:
        engine.load(cfg)
        obs = engine.reset(seed=seed)
        sync.ingest_observation(obs)
        truth0 = engine.get_ground_truth()
        robot_xs.append(truth0.robot.pose.x)
        robot_ys.append(truth0.robot.pose.y)
        if truth0.humans:
            human_xs.append(truth0.humans[0].pose.x)

        for tick in range(max_ticks):
            t_ns = obs.stamp.timestamp.time_ns
            view = reader.build_view(t_ns, tick=tick, past_actions=past_actions)
            assert_policy_view_clean(view)
            plan = controller.plan(view)

            planning_times_ms.append(plan.planning_time_ms)
            cmd_vx_list.append(plan.cmd_filtered.linear_x)
            cmd_vy_list.append(plan.cmd_filtered.linear_y)
            cmd_wz_list.append(plan.cmd_filtered.angular_z)
            req_vx_list.append(plan.cmd_requested.linear_x)
            statuses.append(plan.planning_status)
            if plan.safety_override and plan.safety_override_reason is not None:
                override_reasons.append(plan.safety_override_reason)

            action = plan.to_robot_action("robot", tick)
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
            obs = res.observation

            gt = res.ground_truth
            robot_xs.append(gt.robot.pose.x)
            robot_ys.append(gt.robot.pose.y)
            if gt.humans:
                human_xs.append(gt.humans[0].pose.x)
            final_goal_dist_m = hypot(
                gt.robot.pose.x - world.scene.robot.goal.x,
                gt.robot.pose.y - world.scene.robot.goal.y,
            )
            if view.odom_pose_est is not None:
                ox, oy, _ = view.odom_pose_est
                wx = x0 + c0 * ox - s0 * oy
                wy = y0 + s0 * ox + c0 * oy
                odom_errs_m.append(hypot(wx - gt.robot.pose.x, wy - gt.robot.pose.y))
            if res.clearance is not None:
                min_wall_clear = min(min_wall_clear, res.clearance.robot_wall_m)
                if res.clearance.robot_human_m is not None:
                    min_human_clear = min(min_human_clear, res.clearance.robot_human_m)
            total_contacts += sum(
                1 for c in res.contacts if c.kind in ("robot_wall", "robot_human")
            )

            if record_trace and (tick % 4 == 0 or res.terminated or res.truncated):
                trace_samples.append(
                    {
                        "tick": tick,
                        "time_ns": t_ns,
                        "plan": plan.to_summary_dict(),
                        "gt_robot_xy_m": [gt.robot.pose.x, gt.robot.pose.y],
                        "gt_human_xy_m": [
                            [h.pose.x, h.pose.y] for h in gt.humans
                        ],
                    }
                )

            if res.terminated or res.truncated:
                end_reason = res.end_reason
                break
        else:
            end_reason = "tick_cap_reached"
    finally:
        engine.close()

    pt_arr = np.asarray(planning_times_ms, dtype=np.float64)
    return {
        "episode_id": episode_id,
        "ticks": len(planning_times_ms),
        "end_reason": end_reason,
        "total_contacts": total_contacts,
        "final_goal_dist_m": final_goal_dist_m,
        "odom_ate_rmse_m": (
            float(np.sqrt(np.mean(np.square(odom_errs_m)))) if odom_errs_m else 0.0
        ),
        "max_odom_err_m": float(max(odom_errs_m)) if odom_errs_m else 0.0,
        "final_odom_err_m": float(odom_errs_m[-1]) if odom_errs_m else 0.0,
        "min_wall_clearance_m": min_wall_clear,
        "min_human_clearance_m": (
            min_human_clear if np.isfinite(min_human_clear) else None
        ),
        "min_cmd_vx_mps": float(min(cmd_vx_list)),
        "max_cmd_vx_mps": float(max(cmd_vx_list)),
        "min_req_vx_mps": float(min(req_vx_list)),
        "max_abs_cmd_vy_mps": float(max(abs(v) for v in cmd_vy_list)),
        "max_abs_cmd_wz_radps": float(max(abs(v) for v in cmd_wz_list)),
        "max_cmd_linear_speed_mps": float(
            max(hypot(vx, vy) for vx, vy in zip(cmd_vx_list, cmd_vy_list, strict=True))
        ),
        "safety_override_count": len(override_reasons),
        "unique_override_reasons": sorted(set(override_reasons)),
        "status_counts": {s: statuses.count(s) for s in sorted(set(statuses))},
        "planning_time_ms": {
            "mean": float(np.mean(pt_arr)),
            "p50": float(np.percentile(pt_arr, 50)),
            "p95": float(np.percentile(pt_arr, 95)),
            "max": float(np.max(pt_arr)),
        },
        "robot_x_range_m": [float(min(robot_xs)), float(max(robot_xs))],
        "robot_y_range_m": [float(min(robot_ys)), float(max(robot_ys))],
        "human_x_range_m": (
            [float(min(human_xs)), float(max(human_xs))] if human_xs else None
        ),
        "trace_samples": trace_samples,
    }


def test_t01_empty_route_navigation() -> None:
    """T01: Empty straight corridor — MPPI reaches goal smoothly with 0 contacts."""
    cfg = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        include_depth=True,
        extra_overrides=["scenarios.humans=[]"],
    )
    out = _run_mppi_episode(
        cfg,
        episode_id="t01_empty_route",
        seed=90701,
        mppi_seed=101,
        human_backend_id=None,
        max_ticks=320,
        include_depth=True,
        record_trace=True,
    )
    assert out["end_reason"] == "goal_reached"
    assert out["total_contacts"] == 0
    assert out["min_cmd_vx_mps"] >= -1e-9
    assert out["min_wall_clearance_m"] > 0.15

    _write_evidence("t01_empty_route", {"test": "T01", "status": "PASS", **out})


def test_t02_mecanum_rollout_vs_native_execution() -> None:
    """T02: Compare MPPI Mecanum kinematics rollout against native MuJoCo execution."""
    cfg = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        include_depth=False,
        extra_overrides=["scenarios.humans=[]", "worlds.width_m=2.1"],
    )
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    drive = mppi_cfg.to_drive_profile()

    cases = [
        ("forward", Twist2D(0.40, 0.0, 0.0)),
        ("lateral_left", Twist2D(0.0, 0.30, 0.0)),
        ("diagonal_turn", Twist2D(0.30, -0.20, 0.45)),
    ]
    results: dict[str, Any] = {}
    for label, target_twist in cases:
        engine = SimulationLifecycle(MuJoCoAdapter())
        try:
            engine.load(cfg)
            obs = engine.reset(seed=90702)
            truth0 = engine.get_ground_truth()
            x0, y0, yaw0 = truth0.robot.pose.x, truth0.robot.pose.y, truth0.robot.pose.yaw
            c0, s0 = cos(yaw0), sin(yaw0)

            # Collect 20 ticks (1.0 s) of actual limited commands and compare RK2 rollout vs GT.
            applied_seq = []
            prev = Twist2D(0.0, 0.0, 0.0)
            for _ in range(20):
                lim = drive.limit(target_twist, prev, mppi_cfg.control_dt_s)
                applied_seq.append([lim.linear_x, lim.linear_y, lim.angular_z])
                prev = lim
                res = engine.step(_make_action(obs.stamp.timestamp, target_twist))
                obs = res.observation
            gt_end = engine.get_ground_truth().robot.pose
            dx_w = gt_end.x - x0
            dy_w = gt_end.y - y0
            gt_odom_end = np.array(
                [c0 * dx_w + s0 * dy_w, -s0 * dx_w + c0 * dy_w, gt_end.yaw - yaw0]
            )
            pred_states = rollout_mecanum_odom(
                (0.0, 0.0, 0.0),
                np.asarray(applied_seq, dtype=np.float64),
                dt_s=mppi_cfg.control_dt_s,
            )
            pred_end = pred_states[-1]
            pos_err = float(np.hypot(pred_end[0] - gt_odom_end[0], pred_end[1] - gt_odom_end[1]))
            yaw_err = float(abs((pred_end[2] - gt_odom_end[2] + np.pi) % (2 * np.pi) - np.pi))
            assert pos_err < 0.06
            assert yaw_err < 0.08
            results[label] = {
                "pred_end_odom": [float(v) for v in pred_end],
                "gt_end_odom": [float(v) for v in gt_odom_end],
                "pos_err_m": pos_err,
                "yaw_err_rad": yaw_err,
            }
        finally:
            engine.close()

    _write_evidence("t02_mecanum_rollout_vs_exec", {"test": "T02", "status": "PASS", "cases": results})


def _make_action(timestamp: Any, twist: Twist2D) -> Any:
    from narrow_nav.core.actions import RobotAction

    return RobotAction("robot", twist, timestamp)


def test_t03_static_obstacle_avoidance() -> None:
    """T03: Static obstacle blocking corridor centerline — MPPI avoids laterally and reaches goal."""
    cfg = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        include_depth=True,
        extra_overrides=[
            "worlds.width_m=2.1",
            "scenarios.robot.initial_pose=[-3.0,0.0,0.0]",
            "scenarios.robot.goal=[2.6,0.0]",
            # Stationary obstacle cylinder directly blocking the straight centerline at (0.0, 0.0).
            "scenarios.humans=[{id:human_01,initial_pose:[0.0,0.0,-3.141592653589793],goal:[0.0,0.0]}]",
        ],
    )
    out = _run_mppi_episode(
        cfg,
        episode_id="t03_static_obstacle",
        seed=90703,
        mppi_seed=103,
        human_backend_id=None,  # Stationary obstacle
        max_ticks=400,
        include_depth=True,
        record_trace=True,
    )
    assert out["end_reason"] == "goal_reached"
    assert out["total_contacts"] == 0
    assert out["max_abs_cmd_vy_mps"] > 0.05
    assert out["min_cmd_vx_mps"] >= -1e-9

    _write_evidence("t03_static_obstacle", {"test": "T03", "status": "PASS", **out})


def test_t04_feasible_fa_lateral_pass() -> None:
    """T04: Feasible wide FA corridor (2.1 m) with active ORCA human — smooth lateral pass."""
    cfg = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="orca",
        include_depth=True,
        extra_overrides=[
            "worlds.width_m=2.1",
            "worlds.length_m=12.0",
            "scenarios.robot.initial_pose=[-3.5,-0.14,0.0]",
            "scenarios.robot.goal=[3.0,-0.14]",
            "scenarios.humans=[{id:human_01,initial_pose:[3.4,0.19,-3.141592653589793],goal:[-3.9,0.19]}]",
        ],
    )
    out = _run_mppi_episode(
        cfg,
        episode_id="t04_fa_lateral_pass",
        seed=90704,
        mppi_seed=104,
        human_backend_id="orca",
        max_ticks=420,
        include_depth=True,
        record_trace=True,
    )
    assert out["end_reason"] == "goal_reached"
    assert out["total_contacts"] == 0
    assert out["min_cmd_vx_mps"] >= -1e-9
    assert out["max_abs_cmd_vy_mps"] > 0.05
    assert out["min_human_clearance_m"] is not None
    assert out["min_human_clearance_m"] > 0.0

    _write_evidence("t04_fa_lateral_pass", {"test": "T04", "status": "PASS", **out})


def test_t05_feasible_nd_doorway_wait_and_resume() -> None:
    """T05: Feasible ND narrow doorway (1.0 m) — robot yields/waits for ORCA human then resumes through doorway."""
    cfg = _compose_nav_config(
        world="benchmark_doorway",
        scenario="head_on",
        humans="orca",
        include_depth=False,
        duration_ns=35_000_000_000,
        extra_overrides=[
            "corridor_width=w120",
            "corridor_width.width_m=1.0",
            "scenarios.world_id=benchmark_doorway",
            "scenarios.robot.initial_pose=[-2.7,-0.45,0.0]",
            "scenarios.robot.goal=[2.65,0.0]",
            "scenarios.humans=[{id:human_01,initial_pose:[2.2,0.0,-3.141592653589793],goal:[-3.3,0.45]}]",
        ],
    )
    out = _run_mppi_episode(
        cfg,
        episode_id="t05_nd_doorway_wait_resume",
        seed=90705,
        mppi_seed=105,
        human_backend_id="orca",
        max_ticks=520,
        include_depth=False,
        record_trace=True,
    )
    assert out["end_reason"] == "goal_reached"
    assert out["total_contacts"] == 0
    assert out["min_cmd_vx_mps"] >= -1e-9
    assert out["min_human_clearance_m"] is not None
    assert out["min_human_clearance_m"] > 0.0

    _write_evidence("t05_nd_wait_resume", {"test": "T05", "status": "PASS", **out})


def test_t06_infeasible_corridor_safe_stop_no_fake_success() -> None:
    """T06: Infeasible 0.90 m corridor completely blocked by stationary human — safe stop, 0 contacts, NO fake success."""
    cfg = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        include_depth=True,
        duration_ns=12_000_000_000,
        extra_overrides=[
            "worlds.width_m=0.90",
            "worlds.length_m=10.0",
            "scenarios.robot.initial_pose=[-2.5,0.0,0.0]",
            "scenarios.robot.goal=[2.5,0.0]",
            # Stationary human centered in 0.90 m corridor -> only 0.20 m on each side (< 0.24 m robot width!).
            "scenarios.humans=[{id:human_01,initial_pose:[0.0,0.0,-3.141592653589793],goal:[0.0,0.0]}]",
        ],
    )
    out = _run_mppi_episode(
        cfg,
        episode_id="t06_infeasible_safe_stop",
        seed=90706,
        mppi_seed=106,
        human_backend_id=None,
        max_ticks=220,
        include_depth=True,
        record_trace=True,
    )
    assert out["end_reason"] != "goal_reached"
    assert out["total_contacts"] == 0
    assert out["min_cmd_vx_mps"] >= -1e-9
    # Robot must stop safely in front of the blocking human (never crossing x=0) with near-zero final speed.
    assert out["robot_x_range_m"][1] < -0.35
    tail_vx = [s["plan"]["cmd_filtered"][0] for s in out["trace_samples"][-5:]]
    assert tail_vx and float(np.mean(tail_vx)) < 0.08

    _write_evidence("t06_infeasible_safe_stop", {"test": "T06", "status": "PASS", **out})


def test_t07_dynamic_crossing_occlusion_following_and_group() -> None:
    """T07: Dynamic IN crossing, BC blind-corner occlusion, OT following & MG small-group fixtures."""
    # 1. IN: Dynamic crossing paths with active ORCA human emerging from occluded intersection corner.
    cfg_in = _compose_nav_config(
        world="intersection",
        scenario="intersection",
        humans="orca",
        include_depth=False,
        duration_ns=30_000_000_000,
    )
    out_in = _run_mppi_episode(
        cfg_in,
        episode_id="t07_in_crossing",
        seed=90707,
        mppi_seed=107,
        human_backend_id="orca",
        max_ticks=420,
        include_depth=False,
        record_trace=True,
    )
    assert out_in["total_contacts"] == 0
    assert out_in["min_cmd_vx_mps"] >= -1e-9

    # 2. BC: Blind corner occlusion (robot follows static path around 90-deg corner, no pocket search).
    cfg_bc = _compose_nav_config(
        world="blind_corner",
        scenario="blind_corner",
        humans="orca",
        include_depth=False,
        duration_ns=30_000_000_000,
    )
    out_bc = _run_mppi_episode(
        cfg_bc,
        episode_id="t07_bc_blind_corner",
        seed=90708,
        mppi_seed=108,
        human_backend_id="orca",
        max_ticks=420,
        include_depth=False,
        record_trace=True,
    )
    assert out_bc["total_contacts"] == 0
    assert out_bc["min_cmd_vx_mps"] >= -1e-9

    # 3. OT: Same-direction following in narrow 1.2 m corridor with slower ORCA human ahead.
    cfg_ot = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="orca",
        include_depth=False,
        duration_ns=20_000_000_000,
        extra_overrides=[
            "worlds.width_m=1.2",
            "worlds.length_m=12.0",
            "scenarios.robot.initial_pose=[-4.0,0.0,0.0]",
            "scenarios.robot.goal=[3.5,0.0]",
            "scenarios.humans=[{id:human_01,initial_pose:[-1.8,0.0,0.0],goal:[4.5,0.0]}]",
            "scenarios.human_profile.max_speed_mps=0.45",
        ],
    )
    out_ot = _run_mppi_episode(
        cfg_ot,
        episode_id="t07_ot_following",
        seed=90709,
        mppi_seed=109,
        human_backend_id="orca",
        max_ticks=320,
        include_depth=False,
    )
    assert out_ot["total_contacts"] == 0
    assert out_ot["min_cmd_vx_mps"] >= -1e-9

    # 4. MG: Small group (3 active ORCA humans) in 2.1 m corridor.
    cfg_mg = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="orca",
        include_depth=False,
        duration_ns=25_000_000_000,
        extra_overrides=[
            "worlds.width_m=2.1",
            "worlds.length_m=12.0",
            "scenarios.robot.initial_pose=[-4.0,-0.45,0.0]",
            "scenarios.robot.goal=[3.5,-0.45]",
            (
                "scenarios.humans=["
                "{id:human_01,initial_pose:[2.5,0.45,-3.141592653589793],goal:[-4.5,0.45]},"
                "{id:human_02,initial_pose:[3.3,0.15,-3.141592653589793],goal:[-4.5,0.15]},"
                "{id:human_03,initial_pose:[4.1,0.55,-3.141592653589793],goal:[-4.5,0.55]}]"
            ),
        ],
    )
    out_mg = _run_mppi_episode(
        cfg_mg,
        episode_id="t07_mg_small_group",
        seed=90710,
        mppi_seed=110,
        human_backend_id="orca",
        max_ticks=360,
        include_depth=False,
    )
    assert out_mg["total_contacts"] == 0
    assert out_mg["min_cmd_vx_mps"] >= -1e-9

    _write_evidence(
        "t07_dynamic_crossing_occlusion_ot_mg",
        {
            "test": "T07",
            "status": "PASS",
            "IN_crossing": {k: v for k, v in out_in.items() if k != "trace_samples"},
            "BC_blind_corner": {k: v for k, v in out_bc.items() if k != "trace_samples"},
            "OT_following": {k: v for k, v in out_ot.items() if k != "trace_samples"},
            "MG_small_group": {k: v for k, v in out_mg.items() if k != "trace_samples"},
        },
    )


def test_t08_action_constraints_and_no_gt_leakage() -> None:
    """T08: Verify strict Mecanum limits, no reverse/pocket policy, and zero GT/MuJoCo imports."""
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    drive = mppi_cfg.to_drive_profile()

    # 1. Config rejects reverse recovery and pocket search explicitly (D17).
    with pytest.raises(Exception, match="reverse"):
        MPPIBaselineConfig(allow_reverse_recovery=True)
    with pytest.raises(Exception, match="pocket"):
        MPPIBaselineConfig(allow_pocket_search=True)
    with pytest.raises(Exception, match="min_vx_mps"):
        MPPIBaselineConfig(min_vx_mps=-0.1)

    # 2. Verify src/narrow_nav/navigation/ has ZERO mujoco or GroundTruthState imports (AST check).
    import ast

    nav_dir = REPO_ROOT / "src" / "narrow_nav" / "navigation"
    for py_file in nav_dir.glob("*.py"):
        tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert not alias.name.startswith("mujoco")
            elif isinstance(node, ast.ImportFrom):
                mod = node.module or ""
                assert not mod.startswith("mujoco")
                for alias in node.names:
                    assert alias.name != "GroundTruthState"

    # 3. Verify plan() rejects any GT object directly and all executed commands satisfy DriveProfile.
    cfg = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="orca",
        include_depth=True,
    )
    world = build_world(cfg)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
    )
    sync = CausalSensorSynchronizer(_sync_specs(include_depth=True))
    tracker = SensorHumanTracker(bundle, TrackerConfig(enabled=True))
    reader = PolicyObservationReader(
        episode_id="t08_constraints",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync,
        calibration=bundle,
        tracker=tracker,
    )
    ctrl = MPPIBaselineController(mppi_cfg, bundle)
    ctrl.reset(
        episode_id="t08_constraints",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        seed=90708,
        static_collision=world.scene.collision,
    )
    engine = SimulationLifecycle(
        MuJoCoAdapter(human_motion_enabled=True),
        human_backend=create_human_backend("orca"),
    )
    max_wheel_radps = 0.0
    max_lin_accel = 0.0
    max_ang_accel = 0.0
    min_vx = float("inf")
    try:
        engine.load(cfg)
        obs = engine.reset(seed=90708)
        sync.ingest_observation(obs)

        # Passing GroundTruthState directly to controller.plan MUST fail closed.
        with pytest.raises(ContractError):
            ctrl.plan(engine.get_ground_truth())  # type: ignore[arg-type]

        prev_cmd = Twist2D(0.0, 0.0, 0.0)
        for tick in range(30):
            view = reader.build_view(obs.stamp.timestamp.time_ns, tick=tick)
            plan = ctrl.plan(view)
            cmd = plan.cmd_filtered
            min_vx = min(min_vx, cmd.linear_x)
            assert cmd.linear_x >= mppi_cfg.min_vx_mps - 1e-12
            assert hypot(cmd.linear_x, cmd.linear_y) <= mppi_cfg.max_linear_speed_mps + 1e-9
            assert abs(cmd.linear_y) <= mppi_cfg.max_vy_mps + 1e-9
            assert abs(cmd.angular_z) <= mppi_cfg.max_omega_radps + 1e-9
            w_peak = max(abs(w) for w in drive.wheel_speeds(cmd))
            max_wheel_radps = max(max_wheel_radps, w_peak)
            assert w_peak <= mppi_cfg.wheel_speed_limit_radps + 1e-9

            a_lin = hypot(cmd.linear_x - prev_cmd.linear_x, cmd.linear_y - prev_cmd.linear_y) / mppi_cfg.control_dt_s
            a_ang = abs(cmd.angular_z - prev_cmd.angular_z) / mppi_cfg.control_dt_s
            max_lin_accel = max(max_lin_accel, a_lin)
            max_ang_accel = max(max_ang_accel, a_ang)
            assert a_lin <= mppi_cfg.max_linear_acceleration_mps2 + 1e-6
            assert a_ang <= mppi_cfg.max_angular_acceleration_radps2 + 1e-6

            prev_cmd = cmd
            res = engine.step(plan.to_robot_action("robot", tick))
            obs = res.observation
            sync.ingest_samples(res.sensor_samples)
    finally:
        engine.close()

    _write_evidence(
        "t08_constraints_and_no_gt",
        {
            "test": "T08",
            "status": "PASS",
            "min_vx_mps": min_vx,
            "max_wheel_speed_radps": max_wheel_radps,
            "max_linear_accel_mps2": max_lin_accel,
            "max_angular_accel_radps2": max_ang_accel,
            "horizon_interface": mppi_cfg.horizon_interface_dict(),
            "navigation_mujoco_or_gt_imports": 0,
            "direct_gt_injection_blocked": True,
        },
    )


def test_t09_reproducible_sampler() -> None:
    """T09: Same seed produces bit-exact identical MPPI samples, costs, weights & controls; different seed differs."""
    cfg = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        include_depth=True,
    )
    world = build_world(cfg)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
    )
    sync = CausalSensorSynchronizer(_sync_specs(include_depth=True))
    tracker = SensorHumanTracker(bundle, TrackerConfig(enabled=True))
    reader = PolicyObservationReader(
        episode_id="t09_repro",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync,
        calibration=bundle,
        tracker=tracker,
    )

    engine = SimulationLifecycle(MuJoCoAdapter())
    try:
        engine.load(cfg)
        obs = engine.reset(seed=90709)
        sync.ingest_observation(obs)
        view = reader.build_view(obs.stamp.timestamp.time_ns, tick=0)

        ctrl_a = MPPIBaselineController(mppi_cfg, bundle)
        ctrl_b = MPPIBaselineController(mppi_cfg, bundle)
        ctrl_c = MPPIBaselineController(mppi_cfg, bundle)

        for c_inst, s_val in ((ctrl_a, 424242), (ctrl_b, 424242), (ctrl_c, 999999)):
            c_inst.reset(
                episode_id="t09_repro",
                mission_initial_pose_world=world.scene.robot.pose,
                mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
                seed=s_val,
                static_collision=world.scene.collision,
            )

        plan_a = ctrl_a.plan(view)
        plan_b = ctrl_b.plan(view)
        plan_c = ctrl_c.plan(view)

        assert np.array_equal(plan_a.sampled_controls, plan_b.sampled_controls)
        assert np.array_equal(plan_a.sampled_trajectories, plan_b.sampled_trajectories)
        assert np.array_equal(plan_a.candidate_costs, plan_b.candidate_costs)
        assert np.array_equal(plan_a.cost_components, plan_b.cost_components)
        assert np.array_equal(plan_a.candidate_weights, plan_b.candidate_weights)
        assert np.array_equal(plan_a.optimized_controls, plan_b.optimized_controls)
        assert plan_a.cmd_filtered == plan_b.cmd_filtered

        assert not np.array_equal(plan_a.sampled_controls, plan_c.sampled_controls)
    finally:
        engine.close()

    _write_evidence(
        "t09_reproducible_sampler",
        {
            "test": "T09",
            "status": "PASS",
            "same_seed_bit_exact": True,
            "different_seed_distinct": True,
            "sampled_controls_shape": list(plan_a.sampled_controls.shape),
            "cost_components_shape": list(plan_a.cost_components.shape),
        },
    )


def test_t10_latency_p95_fallback_and_horizon_interface() -> None:
    """T10: Measure planner P95 latency (< 50 ms deadline), missing-sensor & deadline fallback, and P2.3 hook."""
    cfg = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="orca",
        include_depth=True,
    )
    out = _run_mppi_episode(
        cfg,
        episode_id="t10_latency_profile",
        seed=90710,
        mppi_seed=110,
        human_backend_id="orca",
        max_ticks=80,
        include_depth=True,
    )
    assert out["ticks"] >= 60
    assert out["planning_time_ms"]["p95"] < 45.0

    # Test explicit fallback #1: missing required sensors (empty synchronizer at reset).
    world = build_world(cfg)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
    )
    empty_sync = CausalSensorSynchronizer(_sync_specs(include_depth=True))
    empty_reader = PolicyObservationReader(
        episode_id="t10_fallback_missing",
        mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
        mission_goal_world_xy=(3.0, 0.0),
        synchronizer=empty_sync,
        calibration=bundle,
        tracker=None,
    )
    ctrl_fb = MPPIBaselineController(mppi_cfg, bundle)
    ctrl_fb.reset(
        episode_id="t10_fallback_missing",
        mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
        mission_goal_world_xy=(3.0, 0.0),
        seed=777,
    )
    missing_view = empty_reader.build_view(0, tick=0)
    plan_missing = ctrl_fb.plan(missing_view)
    assert plan_missing.planning_status == "fallback"
    assert plan_missing.safety_override is True
    assert "missing_required_sensors" in (plan_missing.safety_override_reason or "")
    assert plan_missing.cmd_filtered == Twist2D(0.0, 0.0, 0.0)

    # Test explicit fallback #2: tight planning deadline triggers deadline fallback cleanly.
    # Only the real-time enforce_wall_clock mode acts on overruns (D20); capture uses record_only.
    tight_cfg = replace(
        mppi_cfg, max_planning_time_ms=0.0001, planning_deadline_mode="enforce_wall_clock"
    )
    sync_live = CausalSensorSynchronizer(_sync_specs(include_depth=False))
    reader_live = PolicyObservationReader(
        episode_id="t10_fallback_deadline",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync_live,
        calibration=bundle,
        tracker=None,
    )
    ctrl_tight = MPPIBaselineController(tight_cfg, bundle)
    ctrl_tight.reset(
        episode_id="t10_fallback_deadline",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        seed=778,
    )
    eng = SimulationLifecycle(MuJoCoAdapter())
    try:
        eng.load(cfg)
        obs0 = eng.reset(seed=90711)
        sync_live.ingest_observation(obs0)
        plan_deadline = ctrl_tight.plan(reader_live.build_view(0, tick=0))
    finally:
        eng.close()
    assert plan_deadline.planning_status == "fallback"
    assert plan_deadline.safety_override is True
    assert plan_deadline.safety_override_reason == "planning_deadline_exceeded"
    assert plan_deadline.planning_deadline_exceeded is True
    assert plan_deadline.cmd_filtered == Twist2D(0.0, 0.0, 0.0)

    # Verify unified 3.0 s MPPI/WM horizon (H=30 @ 0.10 s = 3.0 s) vs native control_dt (0.05 s) with no extension.
    h_iface = mppi_cfg.horizon_interface_dict()
    assert h_iface["horizon_steps_H"] == 30
    assert h_iface["model_dt_s"] == 0.10
    assert h_iface["control_dt_s"] == 0.05
    assert h_iface["horizon_duration_s"] == pytest.approx(3.0)
    assert h_iface["unified_with_world_model"] is True
    assert h_iface["action_sequence_extension_enabled"] is False

    _write_evidence(
        "t10_latency_fallback_profile",
        {
            "test": "T10",
            "status": "PASS",
            "config_sha256": mppi_cfg.config_sha256,
            "horizon_interface": h_iface,
            "profiled_ticks": out["ticks"],
            "planning_time_ms": out["planning_time_ms"],
            "missing_sensor_fallback": {
                "status": plan_missing.planning_status,
                "reason": plan_missing.safety_override_reason,
            },
            "deadline_fallback": {
                "status": plan_deadline.planning_status,
                "reason": plan_deadline.safety_override_reason,
            },
        },
    )


def test_d17_measure_long_route_clean_sensors_and_d03() -> None:
    """D17-MEASURE: Long-route IN/BC/OT/MG with 100% clean sensors, unified H=30, and D03 (0.33154018 m)."""
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    assert mppi_cfg.horizon_steps == 30
    assert mppi_cfg.model_dt_s == pytest.approx(0.10)

    cases = (
        (
            "IN_crossing",
            "intersection",
            "intersection",
            30_000_000_000,
            420,
            90707,
            107,
            None,
        ),
        (
            "BC_blind_corner",
            "blind_corner",
            "blind_corner",
            30_000_000_000,
            420,
            90708,
            108,
            None,
        ),
        (
            "OT_following",
            "corridor",
            "head_on",
            20_000_000_000,
            320,
            90709,
            109,
            [
                "worlds.width_m=1.2",
                "worlds.length_m=12.0",
                "scenarios.robot.initial_pose=[-4.0,0.0,0.0]",
                "scenarios.robot.goal=[3.5,0.0]",
                "scenarios.humans=[{id:human_01,initial_pose:[-1.8,0.0,0.0],goal:[4.5,0.0]}]",
                "scenarios.human_profile.max_speed_mps=0.45",
            ],
        ),
        (
            "MG_small_group",
            "corridor",
            "head_on",
            25_000_000_000,
            360,
            90710,
            110,
            [
                "worlds.width_m=2.1",
                "worlds.length_m=12.0",
                "scenarios.robot.initial_pose=[-4.0,-0.45,0.0]",
                "scenarios.robot.goal=[3.5,-0.45]",
                (
                    "scenarios.humans=["
                    "{id:human_01,initial_pose:[2.5,0.45,-3.141592653589793],goal:[-4.5,0.45]},"
                    "{id:human_02,initial_pose:[3.3,0.15,-3.141592653589793],goal:[-4.5,0.15]},"
                    "{id:human_03,initial_pose:[4.1,0.55,-3.141592653589793],goal:[-4.5,0.55]}]"
                ),
            ],
        ),
    )

    summary: dict[str, dict[str, Any]] = {}
    for backend in ("scripted", "scripted_noncoop"):
        summary[backend] = {}
        for name, world, scenario, dur_ns, max_ticks, ep_seed, mppi_seed, extra in cases:
            cfg = _compose_nav_config(
                world=world,
                scenario=scenario,
                humans=backend,
                include_depth=False,
                duration_ns=dur_ns,
                goal_tolerance_m=0.33154018,
                extra_overrides=extra,
            )
            out = _run_mppi_episode(
                cfg,
                episode_id=f"d17_{backend}_{name.lower()}",
                seed=ep_seed,
                mppi_seed=mppi_seed,
                human_backend_id=backend,
                mppi_cfg=mppi_cfg,
                max_ticks=max_ticks,
                include_depth=False,
            )
            assert out["end_reason"] == "goal_reached", (backend, name, out)
            assert out["total_contacts"] == 0
            assert out["final_goal_dist_m"] <= 0.33154018
            assert out["final_odom_err_m"] < 0.10
            assert out["min_cmd_vx_mps"] >= -1e-9
            assert out["planning_time_ms"]["p95"] < mppi_cfg.max_planning_time_ms
            summary[backend][name] = {
                k: v for k, v in out.items() if k != "trace_samples"
            }

    _write_evidence(
        "d17_measure_clean_h30_d03",
        {
            "experiment": "D17-MEASURE",
            "status": "PASS",
            "mppi_horizon_steps": mppi_cfg.horizon_steps,
            "mppi_model_dt_s": mppi_cfg.model_dt_s,
            "d03_goal_tolerance_m": 0.33154018,
            "simulation_sensor_noise_enabled": False,
            "results": summary,
        },
    )
