"""TASK 09.08 test suite: P2.3 MPPI planning trace recorder, atomic publisher & verifier.

Covers all Required Tests T01-T08 from ``docs/tasks/dataset/TASK_09_08.md`` on native
MuJoCo with causal ``full_p22`` sensors, active ORCA humans, ``PolicyObservationReader``,
``MPPIBaselineController``, ``MPPITraceRecorder``, and ``MPPITraceReader``.
Emits structured verification evidence to ``runs/task_09_08_local/evidence/``.
"""

from __future__ import annotations

import json
import shutil
import tracemalloc
from dataclasses import replace
from math import hypot
from pathlib import Path
from time import perf_counter
from typing import Any

import numpy as np
import pytest
from hydra import compose, initialize_config_dir

from narrow_nav.core.errors import ContractError
from narrow_nav.core.types import Pose2D, Twist2D
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.navigation import (
    CRITIC_NAMES,
    P23_ALL_21_FIELDS,
    MPPIBaselineConfig,
    MPPIBaselineController,
    MPPITraceReader,
    MPPITraceRecorder,
    MPPITraceStorageProfile,
    load_mppi_baseline_config,
    load_mppi_trace_profile,
    project_mecanum_controls,
    rollout_mecanum_odom,
)
from narrow_nav.perception import (
    ActionSubtick,
    CausalSensorSynchronizer,
    PolicyObservationReader,
    PolicyObservationView,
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
TRACE_CFG_PATH = CONFIG_DIR / "navigation" / "mppi_trace_v1.yaml"
EVIDENCE_DIR = REPO_ROOT / "runs" / "task_09_08_local" / "evidence"


def _write_evidence(name: str, payload: dict[str, Any]) -> Path:
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    path = EVIDENCE_DIR / f"{name}.json"
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return path


def _compose_nav_config(
    *,
    world: str = "corridor",
    scenario: str = "head_on",
    humans: str = "orca",
    include_depth: bool = True,
    duration_ns: int = 20_000_000_000,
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
        "experiments.goal_tolerance_m=0.33154018",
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


def _record_native_episode(
    cfg: Any,
    *,
    episode_id: str,
    seed: int,
    mppi_seed: int,
    output_dir: Path,
    human_backend_id: str | None = "orca",
    mppi_cfg: MPPIBaselineConfig | None = None,
    storage_profile: MPPITraceStorageProfile | None = None,
    trace_config_sha256: str = "",
    max_ticks: int = 20,
    include_depth: bool = True,
    capture_views_at: set[int] | None = None,
) -> dict[str, Any]:
    """Run closed-loop native MuJoCo episode, recording decision-time P2.3 traces and joins."""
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
        static_collision=world.scene.collision,
    )
    recorder = MPPITraceRecorder(
        episode_id=episode_id,
        mppi_config=config,
        storage_profile=storage_profile,
        trace_config_sha256=trace_config_sha256,
        mppi_seed=mppi_seed,
    )

    backend = (
        create_human_backend(human_backend_id) if human_backend_id is not None else None
    )
    engine = SimulationLifecycle(
        MuJoCoAdapter(human_motion_enabled=human_backend_id is not None),
        human_backend=backend,
    )

    past_actions: list[ActionSubtick] = []
    captured_views: dict[int, tuple[PolicyObservationView, tuple[float, float, float]]] = {}
    gt_robot_poses: list[list[float]] = []
    gt_human_poses: list[list[list[float]]] = []
    plan_before_exec_ok = True

    try:
        engine.load(cfg)
        obs = engine.reset(seed=seed)
        sync.ingest_observation(obs)
        gt0 = engine.get_ground_truth()
        gt_robot_poses.append([gt0.robot.pose.x, gt0.robot.pose.y, gt0.robot.pose.yaw])
        gt_human_poses.append(
            [[h.pose.x, h.pose.y, h.pose.yaw] for h in gt0.humans]
        )

        prev_cmd = Twist2D(0.0, 0.0, 0.0)
        for tick in range(max_ticks):
            t_ns = obs.stamp.timestamp.time_ns
            view = reader.build_view(t_ns, tick=tick, past_actions=past_actions)
            assert_policy_view_clean(view)
            if capture_views_at is not None and tick in capture_views_at:
                captured_views[tick] = (
                    view,
                    (prev_cmd.linear_x, prev_cmd.linear_y, prev_cmd.angular_z),
                )
            plan = controller.plan(view)
            prev_cmd = plan.cmd_filtered

            # Strict causality: decision-time trace MUST be recorded BEFORE engine.step().
            recorder.record_plan(plan, tick=tick)
            if recorder.num_plans != tick + 1 or recorder.num_executions != tick:
                plan_before_exec_ok = False

            action = plan.to_robot_action("robot", tick)
            res = engine.step(action)
            recorder.record_execution(plan_id=plan.plan_id, step_result=res)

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
            gt_robot_poses.append([gt.robot.pose.x, gt.robot.pose.y, gt.robot.pose.yaw])
            gt_human_poses.append(
                [[h.pose.x, h.pose.y, h.pose.yaw] for h in gt.humans]
            )
            if res.terminated or res.truncated:
                break
    finally:
        engine.close()

    t_pub0 = perf_counter()
    published_path = recorder.publish(output_dir)
    publish_ms = (perf_counter() - t_pub0) * 1000.0
    return {
        "published_path": published_path,
        "publish_ms": publish_ms,
        "controller": controller,
        "mppi_cfg": config,
        "captured_views": captured_views,
        "gt_robot_poses": gt_robot_poses,
        "gt_human_poses": gt_human_poses,
        "plan_before_exec_ok": plan_before_exec_ok,
    }


def test_t01_p23_21_fields_shape_and_multi_iteration_alignment(tmp_path: Path) -> None:
    """T01: Verify all 21 P2.3 fields, tensor shapes, row/plan alignment & multi-iteration trace."""
    profile, trace_sha = load_mppi_trace_profile(TRACE_CFG_PATH, "pilot_full_p23")
    cfg = _compose_nav_config(
        world="corridor", scenario="head_on", humans="orca", include_depth=False
    )
    out_dir = tmp_path / "t01_full"
    run = _record_native_episode(
        cfg,
        episode_id="t01_p23_full",
        seed=90801,
        mppi_seed=190801,
        output_dir=out_dir,
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        max_ticks=20,
        include_depth=False,
    )
    reader = MPPITraceReader(run["published_path"])
    summary = reader.verify_integrity()
    assert summary["verified"] is True
    assert summary["num_plans"] == 20
    assert summary["num_executions_joined"] == 20
    assert summary["unavailable_fields"] == []
    assert reader.manifest["storage_profile"]["all_21_p23_fields_present"] is True

    mcfg = run["mppi_cfg"]
    h = mcfg.horizon_steps
    b = mcfg.num_samples
    c = len(CRITIC_NAMES)
    l_pts = mcfg.local_num_points
    h_map = mcfg.costmap_grid_height
    w_map = mcfg.costmap_grid_width

    t = reader.tensors
    assert t["optimized_controls"].shape == (20, h, 3)
    assert t["selected_control_sequence"].shape == (20, h, 3)
    assert t["predicted_states"].shape == (20, h + 1, 3)
    assert t["sampled_controls"].shape == (20, b, h, 3)
    assert t["sampled_trajectories"].shape == (20, b, h + 1, 3)
    assert t["candidate_costs"].shape == (20, b)
    assert t["cost_components"].shape == (20, b, c)
    assert t["candidate_weights"].shape == (20, b)
    assert t["candidate_indices"].shape == (20, b)
    assert t["local_reference_path"].shape == (20, l_pts, 3)
    assert t["local_costmap"].shape == (20, h_map, w_map)
    assert t["local_costmap_lethal_mask"].shape == (20, h_map, w_map)
    assert t["local_goal"].shape == (20, 3)

    # Verify all 21 P2.3 fields are present & aligned on every row.
    for idx in range(20):
        bundle = reader.get_plan_bundle(idx)
        assert tuple(bundle.keys()) == P23_ALL_21_FIELDS
        for k in P23_ALL_21_FIELDS:
            if k != "mppi.safety_override_reason":
                assert bundle[k] is not None, f"missing P2.3 field {k} at row {idx}"
        assert bundle["mppi.plan_id"] == f"t01_p23_full:plan:{idx + 1:06d}"
        assert bundle["mppi.control_dt"] == pytest.approx(mcfg.control_dt_s)
        assert bundle["mppi.model_dt"] == pytest.approx(mcfg.model_dt_s)
        cm_meta = bundle["mppi.local_costmap"]["metadata"]
        assert cm_meta["frame_id"] == "robot_base"
        assert cm_meta["shape"] == [h_map, w_map]
        assert cm_meta["resolution_m"] == pytest.approx(mcfg.costmap_resolution_m)

    # Multi-iteration optimizer convention & per-iteration trace alignment (num_iterations=2).
    multi_cfg = replace(mcfg, num_iterations=2)
    out_multi = tmp_path / "t01_multi_iter"
    run_multi = _record_native_episode(
        cfg,
        episode_id="t01_p23_multi",
        seed=90801,
        mppi_seed=190801,
        output_dir=out_multi,
        mppi_cfg=multi_cfg,
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        max_ticks=8,
        include_depth=False,
    )
    reader_m = MPPITraceReader(run_multi["published_path"])
    summary_m = reader_m.verify_integrity()
    assert summary_m["verified"] is True
    assert reader_m.tensors["iteration_optimized_controls"].shape == (8, 2, h, 3)
    assert reader_m.tensors["iteration_candidate_costs"].shape == (8, 2, b)
    for idx, rec in enumerate(reader_m.plans):
        assert rec["iteration_count"] == 2
        assert rec["iteration_index"] == 1
        assert rec["iteration_convention"] == "all_iterations_with_final_primary"
        assert np.array_equal(
            reader_m.tensors["iteration_optimized_controls"][idx, 1],
            reader_m.tensors["optimized_controls"][idx],
        )
        assert np.array_equal(
            reader_m.tensors["iteration_candidate_costs"][idx, 1],
            reader_m.tensors["candidate_costs"][idx],
        )

    _write_evidence(
        "t01_shape_index_alignment",
        {
            "test": "T01",
            "status": "PASS",
            "trace_config_sha256": trace_sha,
            "p23_field_count": len(P23_ALL_21_FIELDS),
            "all_21_fields": list(P23_ALL_21_FIELDS),
            "tensor_shapes_single_iter": reader.manifest["tensor_shapes"],
            "tensor_shapes_multi_iter": reader_m.manifest["tensor_shapes"],
            "multi_iter_convention": reader_m.plans[0]["iteration_convention"],
        },
    )


def test_t02_finite_costs_weight_normalization_and_no_fabricated_fallback(
    tmp_path: Path,
) -> None:
    """T02: Verify finite costs, exact softmax weight normalization & non-fabricated fallback."""
    profile, trace_sha = load_mppi_trace_profile(TRACE_CFG_PATH, "pilot_full_p23")
    cfg = _compose_nav_config(
        world="corridor", scenario="head_on", humans="orca", include_depth=False
    )
    world = build_world(cfg)
    mcfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
    )

    # 1. Verify optimizer-executed plans on native MuJoCo.
    out_dir = tmp_path / "t02_norm"
    run = _record_native_episode(
        cfg,
        episode_id="t02_weights",
        seed=90802,
        mppi_seed=190802,
        output_dir=out_dir,
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        max_ticks=15,
        include_depth=False,
    )
    reader = MPPITraceReader(run["published_path"])
    summary = reader.verify_integrity()
    assert summary["verified"] is True
    assert summary["optimizer_executed_count"] == 15
    w_all = reader.tensors["candidate_weights"].astype(np.float64)
    c_all = reader.tensors["candidate_costs"].astype(np.float64)
    # Components and totals are each rounded once to float32, so the recomputed sum may
    # differ by a few ULPs of the largest stored cost. With the H=30 horizon, lethal costs
    # reach ~1.4e4, where one float32 ULP is ~9.8e-4 (relative error stays < 1e-6).
    max_abs_cost = float(np.max(np.abs(c_all)))
    assert summary["max_cost_sum_err"] <= 4.0 * float(np.spacing(np.float32(max_abs_cost)))
    assert summary["max_cost_sum_err"] <= 1e-6 * max_abs_cost
    assert summary["max_weight_recomp_err"] < 1e-5

    assert np.all(np.isfinite(w_all))
    assert np.all(np.isfinite(c_all))
    assert float(np.min(w_all)) >= 0.0
    max_sum_dev = float(np.max(np.abs(np.sum(w_all, axis=1) - 1.0)))
    assert max_sum_dev < 1e-5

    # 2. Verify pre-optimizer fallback (missing sensors) does NOT fabricate weights or costs.
    empty_sync = CausalSensorSynchronizer(_sync_specs(include_depth=False))
    empty_reader = PolicyObservationReader(
        episode_id="t02_fallback",
        mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
        mission_goal_world_xy=(3.0, 0.0),
        synchronizer=empty_sync,
        calibration=bundle,
        tracker=None,
    )
    ctrl = MPPIBaselineController(mcfg, bundle)
    ctrl.reset(
        episode_id="t02_fallback",
        mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
        mission_goal_world_xy=(3.0, 0.0),
        seed=190802,
    )
    fb_plan = ctrl.plan(empty_reader.build_view(0, tick=0))
    assert fb_plan.optimizer_executed is False
    assert fb_plan.planning_status == "fallback"
    assert fb_plan.optimized_cost is None
    assert np.all(np.isnan(fb_plan.candidate_costs))
    assert np.all(fb_plan.candidate_weights == 0.0)

    rec = MPPITraceRecorder(
        episode_id="t02_fallback",
        mppi_config=mcfg,
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        mppi_seed=190802,
    )
    rec.record_plan(fb_plan, tick=0)
    fb_dir = rec.publish(tmp_path / "t02_fb_bundle")
    fb_reader = MPPITraceReader(fb_dir)
    fb_summary = fb_reader.verify_integrity()
    assert fb_summary["verified"] is True
    assert fb_summary["optimizer_executed_count"] == 0
    assert fb_reader.plans[0]["weights_available"] is False
    assert fb_reader.plans[0]["costs_available"] is False
    assert fb_reader.plans[0]["candidates_available"] is False
    assert np.all(np.isnan(fb_reader.tensors["candidate_costs"][0]))
    assert np.all(fb_reader.tensors["candidate_weights"][0] == 0.0)

    # 3. Negative guard: recorder must reject fabricated uniform weights when optimizer_executed=False.
    fabricated_weights = np.full(mcfg.num_samples, 1.0 / mcfg.num_samples, dtype=np.float64)
    bad_plan = replace(fb_plan, plan_id="t02_bad:plan:1", candidate_weights=fabricated_weights)
    rec_bad = MPPITraceRecorder(
        episode_id="t02_bad", mppi_config=mcfg, storage_profile=profile
    )
    with pytest.raises(ContractError, match="never fabricated"):
        rec_bad.record_plan(bad_plan, tick=0)

    _write_evidence(
        "t02_costs_weights_fallback",
        {
            "test": "T02",
            "status": "PASS",
            "optimizer_ticks_checked": 15,
            "max_weight_sum_deviation": max_sum_dev,
            "max_cost_sum_err": summary["max_cost_sum_err"],
            "max_weight_recomp_err": summary["max_weight_recomp_err"],
            "fallback_optimizer_executed": fb_plan.optimizer_executed,
            "fallback_weights_all_zero": True,
            "fallback_costs_all_nan": True,
            "fabricated_weights_rejected": True,
        },
    )


def test_t03_recompute_cost_and_rollout_fixture(tmp_path: Path) -> None:
    """T03: Recompute candidate costs, components, softmax weights, controls & rollout from recorded trace."""
    cfg = _compose_nav_config(
        world="corridor", scenario="head_on", humans="orca", include_depth=False
    )
    f64_profile = MPPITraceStorageProfile(
        profile_name="qa_float64_audit",
        tensor_dtype="float64",
        compress_npz=False,
    )
    check_ticks = {0, 4, 8, 12}
    run = _record_native_episode(
        cfg,
        episode_id="t03_recompute",
        seed=90803,
        mppi_seed=190803,
        output_dir=tmp_path / "t03_f64",
        storage_profile=f64_profile,
        max_ticks=15,
        include_depth=False,
        capture_views_at=check_ticks,
    )
    reader = MPPITraceReader(run["published_path"])
    assert reader.verify_integrity()["verified"] is True

    controller: MPPIBaselineController = run["controller"]
    mcfg: MPPIBaselineConfig = run["mppi_cfg"]

    max_errs = {
        "candidate_costs": 0.0,
        "cost_components": 0.0,
        "cost_sum_vs_total": 0.0,
        "softmax_weights": 0.0,
        "optimized_controls": 0.0,
        "sampled_trajectories": 0.0,
        "predicted_states": 0.0,
        "optimized_cost": 0.0,
    }
    feas_mismatches = 0

    for tick in sorted(check_ticks):
        view, prev_twist = run["captured_views"][tick]
        bundle = reader.get_plan_bundle(tick)
        sampled_u = bundle["mppi.sampled_controls"]
        opt_u = bundle["mppi.optimized_controls"]
        rec_costs = bundle["mppi.candidate_costs"]
        rec_comps = bundle["mppi.cost_components"]
        rec_weights = bundle["mppi.candidate_weights"]
        rec_trajs = bundle["mppi.sampled_trajectories"]
        rec_pred = bundle["mppi.predicted_states"]
        rec_opt_cost = float(bundle["mppi.optimized_cost"])
        rec_feas = reader.tensors["action_feasibility_mask"][tick]

        tot, comps, feas, trajs = controller.recompute_costs(
            controls=sampled_u, view=view
        )
        opt_tot, _, _, opt_traj = controller.recompute_costs(
            controls=opt_u, view=view
        )

        # Recompute softmax weights & projected weighted average controls.
        scaled = np.clip(-(tot - float(np.min(tot))) / mcfg.temperature, -60.0, 0.0)
        exp_w = np.exp(scaled)
        w_recomp = exp_w / float(np.sum(exp_w))
        u_raw = np.tensordot(w_recomp, sampled_u, axes=([0], [0]))
        u_recomp = project_mecanum_controls(
            u_raw,
            previous_twist=prev_twist,
            dt_s=mcfg.model_dt_s,
            config=mcfg,
        )
        assert view.odom_pose_est is not None
        pred_recomp = rollout_mecanum_odom(
            view.odom_pose_est, u_recomp, dt_s=mcfg.model_dt_s
        )

        max_errs["candidate_costs"] = max(
            max_errs["candidate_costs"], float(np.max(np.abs(tot - rec_costs)))
        )
        max_errs["cost_components"] = max(
            max_errs["cost_components"], float(np.max(np.abs(comps - rec_comps)))
        )
        max_errs["cost_sum_vs_total"] = max(
            max_errs["cost_sum_vs_total"],
            float(np.max(np.abs(np.sum(rec_comps, axis=1) - rec_costs))),
        )
        max_errs["softmax_weights"] = max(
            max_errs["softmax_weights"], float(np.max(np.abs(w_recomp - rec_weights)))
        )
        max_errs["optimized_controls"] = max(
            max_errs["optimized_controls"], float(np.max(np.abs(u_recomp - opt_u)))
        )
        max_errs["sampled_trajectories"] = max(
            max_errs["sampled_trajectories"], float(np.max(np.abs(trajs - rec_trajs)))
        )
        max_errs["predicted_states"] = max(
            max_errs["predicted_states"],
            float(np.max(np.abs(pred_recomp - rec_pred))),
            float(np.max(np.abs(opt_traj - rec_pred))),
        )
        max_errs["optimized_cost"] = max(
            max_errs["optimized_cost"], abs(float(opt_tot) - rec_opt_cost)
        )
        if not np.array_equal(feas, rec_feas):
            feas_mismatches += 1

    assert feas_mismatches == 0
    for key, err in max_errs.items():
        assert err < 1e-10, f"recompute mismatch on {key}: {err:.3e}"

    _write_evidence(
        "t03_recompute_cost_fixture",
        {
            "test": "T03",
            "status": "PASS",
            "checked_ticks": sorted(check_ticks),
            "feasibility_mask_mismatches": feas_mismatches,
            "max_abs_errors_float64": max_errs,
        },
    )


def test_t04_plan_command_join_stages_and_error_guards(tmp_path: Path) -> None:
    """T04: Verify plan-command join across requested/filtered/limited/executed & negative guards."""
    profile, trace_sha = load_mppi_trace_profile(TRACE_CFG_PATH, "pilot_full_p23")
    cfg = _compose_nav_config(
        world="corridor", scenario="head_on", humans="orca", include_depth=False
    )
    run = _record_native_episode(
        cfg,
        episode_id="t04_join",
        seed=90804,
        mppi_seed=190804,
        output_dir=tmp_path / "t04_join",
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        max_ticks=25,
        include_depth=False,
    )
    reader = MPPITraceReader(run["published_path"])
    assert reader.verify_integrity()["verified"] is True
    assert len(reader.plans) == len(reader.executions) == 25

    max_filt_vs_req = 0.0
    max_filt_vs_lim = 0.0
    max_lim_vs_exe = 0.0
    nonzero_exec_tracking_ticks = 0

    for plan_rec, exec_rec in zip(reader.plans, reader.executions, strict=True):
        assert plan_rec["channel"] == "mppi_decision_trace_only"
        assert exec_rec["channel"] == "execution_join_qa_only"
        assert exec_rec["inference_input"] is False
        assert "runtime_executed" not in plan_rec
        assert "runtime_limited" not in plan_rec
        assert exec_rec["plan_id"] == plan_rec["plan_id"]
        assert exec_rec["row_index"] == plan_rec["row_index"]
        assert exec_rec["tick"] == plan_rec["tick"]
        assert exec_rec["action_apply_timestamp_ns"] == plan_rec["action_apply_timestamp_ns"]
        assert exec_rec["step_end_time_ns"] > exec_rec["action_apply_timestamp_ns"]
        assert exec_rec["mppi_cmd_filtered"] == plan_rec["cmd_filtered"]
        assert exec_rec["mppi_cmd_requested"] == plan_rec["cmd_requested"]

        max_filt_vs_req = max(
            max_filt_vs_req, float(exec_rec["discrepancy_filtered_vs_requested_l2"])
        )
        max_filt_vs_lim = max(
            max_filt_vs_lim, float(exec_rec["discrepancy_filtered_vs_limited_l2"])
        )
        d_exe = float(exec_rec["discrepancy_limited_vs_executed_l2"])
        max_lim_vs_exe = max(max_lim_vs_exe, d_exe)
        if d_exe > 1e-4:
            nonzero_exec_tracking_ticks += 1

    assert max_filt_vs_req == 0.0
    assert max_filt_vs_lim < 1e-6
    assert nonzero_exec_tracking_ticks > 0

    # Negative guards on record_execution: unknown plan_id, duplicate join, timestamp mismatch.
    world = build_world(cfg)
    mcfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
    )
    sync = CausalSensorSynchronizer(_sync_specs(include_depth=False))
    obs_reader = PolicyObservationReader(
        episode_id="t04_guard",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync,
        calibration=bundle,
    )
    ctrl = MPPIBaselineController(mcfg, bundle)
    ctrl.reset(
        episode_id="t04_guard",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        seed=190804,
    )
    engine = SimulationLifecycle(MuJoCoAdapter())
    try:
        engine.load(cfg)
        obs0 = engine.reset(seed=90804)
        sync.ingest_observation(obs0)
        plan0 = ctrl.plan(obs_reader.build_view(0, tick=0))
        res0 = engine.step(plan0.to_robot_action("robot", 0))
    finally:
        engine.close()

    rec = MPPITraceRecorder(episode_id="t04_guard", mppi_config=mcfg, storage_profile=profile)
    with pytest.raises(ContractError, match="unknown plan_id"):
        rec.record_execution(plan_id="nonexistent:plan:000001", step_result=res0)

    rec.record_plan(plan0, tick=0)
    rec.record_execution(plan_id=plan0.plan_id, step_result=res0)
    with pytest.raises(ContractError, match="duplicate execution join"):
        rec.record_execution(plan_id=plan0.plan_id, step_result=res0)

    bad_plan = replace(
        plan0,
        plan_id="t04_guard:plan:000999",
        action_apply_timestamp_ns=50_000_000,
    )
    rec.record_plan(bad_plan, tick=1)
    with pytest.raises(ContractError, match="does not match"):
        rec.record_execution(plan_id=bad_plan.plan_id, step_result=res0)

    _write_evidence(
        "t04_plan_command_join",
        {
            "test": "T04",
            "status": "PASS",
            "joined_ticks": 25,
            "max_filtered_vs_runtime_requested_l2": max_filt_vs_req,
            "max_filtered_vs_runtime_limited_l2": max_filt_vs_lim,
            "max_runtime_limited_vs_executed_l2": max_lim_vs_exe,
            "nonzero_exec_tracking_ticks": nonzero_exec_tracking_ticks,
            "negative_guards_verified": [
                "unknown_plan_id",
                "duplicate_execution_join",
                "apply_timestamp_mismatch",
            ],
        },
    )


def test_t05_safety_override_and_fallback_traces(tmp_path: Path) -> None:
    """T05: Verify success, safety-shield override, missing-sensor fallback & deadline fallback traces."""
    profile, trace_sha = load_mppi_trace_profile(TRACE_CFG_PATH, "pilot_full_p23")
    cfg = _compose_nav_config(
        world="corridor", scenario="head_on", humans="orca", include_depth=False
    )
    world = build_world(cfg)
    mcfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
    )

    # Acquire real native MuJoCo observation for nominal + deadline + safety override tests.
    sync_live = CausalSensorSynchronizer(_sync_specs(include_depth=False))
    obs_reader = PolicyObservationReader(
        episode_id="t05_states",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync_live,
        calibration=bundle,
    )
    eng = SimulationLifecycle(MuJoCoAdapter())
    try:
        eng.load(cfg)
        obs0 = eng.reset(seed=90805)
        sync_live.ingest_observation(obs0)
        view_nom = obs_reader.build_view(0, tick=0)
    finally:
        eng.close()

    # 1. Nominal success trace.
    ctrl_nom = MPPIBaselineController(mcfg, bundle)
    ctrl_nom.reset(
        episode_id="t05_nom",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        seed=190805,
        static_collision=world.scene.collision,
    )
    plan_success = ctrl_nom.plan(view_nom)
    assert plan_success.planning_status == "success"
    assert plan_success.safety_override is False
    assert plan_success.safety_override_reason is None
    assert plan_success.optimizer_executed is True

    # 2. Native MuJoCo safety-shield override (boxed narrow corridor + close human -> all candidates infeasible).
    close_cfg = _compose_nav_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        include_depth=False,
        extra_overrides=[
            "worlds.width_m=0.72",
            "scenarios.robot.initial_pose=[-3.0,0.0,0.0]",
            "scenarios.robot.goal=[3.0,0.0]",
            "scenarios.humans.0.initial_pose=[-2.50,0.0,-3.14159265]",
            "scenarios.humans.0.goal=[-3.0,0.0]",
        ],
    )
    close_world = build_world(close_cfg)
    close_bundle = build_mecanum_calibration(
        depth_config=close_world.depth_camera,
        lidar_config=close_world.lidar,
        imu_config=close_world.imu,
        wheel_encoder_config=close_world.wheel_encoder,
        odometry_config=close_world.odometry,
    )
    sync_close = CausalSensorSynchronizer(_sync_specs(include_depth=False))
    reader_close = PolicyObservationReader(
        episode_id="t05_override",
        mission_initial_pose_world=close_world.scene.robot.pose,
        mission_goal_world_xy=(
            close_world.scene.robot.goal.x,
            close_world.scene.robot.goal.y,
        ),
        synchronizer=sync_close,
        calibration=close_bundle,
    )
    eng_close = SimulationLifecycle(MuJoCoAdapter())
    try:
        eng_close.load(close_cfg)
        obs_c = eng_close.reset(seed=90806)
        sync_close.ingest_observation(obs_c)
        view_close = reader_close.build_view(0, tick=0)
    finally:
        eng_close.close()

    ctrl_ov = MPPIBaselineController(mcfg, close_bundle)
    ctrl_ov.reset(
        episode_id="t05_override",
        mission_initial_pose_world=close_world.scene.robot.pose,
        mission_goal_world_xy=(
            close_world.scene.robot.goal.x,
            close_world.scene.robot.goal.y,
        ),
        seed=190806,
        static_collision=close_world.scene.collision,
    )
    plan_override = ctrl_ov.plan(view_close)
    assert plan_override.safety_override is True
    assert plan_override.safety_override_reason is not None
    assert plan_override.cmd_filtered == Twist2D(0.0, 0.0, 0.0)
    assert plan_override.optimizer_executed is True

    # 3. Missing-sensor fallback (pre-optimizer).
    empty_sync = CausalSensorSynchronizer(_sync_specs(include_depth=False))
    empty_reader = PolicyObservationReader(
        episode_id="t05_missing",
        mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
        mission_goal_world_xy=(3.0, 0.0),
        synchronizer=empty_sync,
        calibration=bundle,
    )
    ctrl_missing = MPPIBaselineController(mcfg, bundle)
    ctrl_missing.reset(
        episode_id="t05_missing",
        mission_initial_pose_world=Pose2D(0.0, 0.0, 0.0),
        mission_goal_world_xy=(3.0, 0.0),
        seed=190807,
    )
    plan_missing = ctrl_missing.plan(empty_reader.build_view(0, tick=0))
    assert plan_missing.planning_status == "fallback"
    assert plan_missing.safety_override is True
    assert "missing_required_sensors" in (plan_missing.safety_override_reason or "")
    assert plan_missing.optimizer_executed is False

    # 4. Deadline-exceeded fallback.
    # Only the real-time enforce_wall_clock mode acts on overruns (D20); capture uses record_only.
    tight_cfg = replace(
        mcfg, max_planning_time_ms=0.0001, planning_deadline_mode="enforce_wall_clock"
    )
    ctrl_dead = MPPIBaselineController(tight_cfg, bundle)
    ctrl_dead.reset(
        episode_id="t05_deadline",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        seed=190808,
    )
    plan_deadline = ctrl_dead.plan(view_nom)
    assert plan_deadline.planning_status == "fallback"
    assert plan_deadline.safety_override is True
    assert plan_deadline.safety_override_reason == "planning_deadline_exceeded"
    assert plan_deadline.planning_deadline_exceeded is True
    assert plan_deadline.optimizer_executed is True
    assert plan_deadline.cmd_filtered == Twist2D(0.0, 0.0, 0.0)

    # Record all 4 trace states into one published bundle and verify full integrity!
    recorder = MPPITraceRecorder(
        episode_id="t05_all_modes",
        mppi_config=mcfg,
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        mppi_seed=190805,
    )
    for idx, p in enumerate((plan_success, plan_override, plan_missing, plan_deadline)):
        recorder.record_plan(p, tick=idx)
    pub = recorder.publish(tmp_path / "t05_modes")
    tr_reader = MPPITraceReader(pub)
    summary = tr_reader.verify_integrity()
    assert summary["verified"] is True
    assert summary["num_plans"] == 4
    assert summary["optimizer_executed_count"] == 3

    _write_evidence(
        "t05_safety_override_fallback",
        {
            "test": "T05",
            "status": "PASS",
            "modes": [
                {
                    "plan_id": r["plan_id"],
                    "planning_status": r["planning_status"],
                    "safety_override": r["safety_override"],
                    "safety_override_reason": r["safety_override_reason"],
                    "optimizer_executed": r["optimizer_executed"],
                    "weights_available": r["weights_available"],
                    "cmd_requested": r["cmd_requested"],
                    "cmd_filtered": r["cmd_filtered"],
                }
                for r in tr_reader.plans
            ],
        },
    )


def test_t06_candidate_availability_causality_and_no_gt_or_candidate_labels(
    tmp_path: Path,
) -> None:
    """T06: Enforce decision-time causality, no future sensor/GT leakage & no candidate->human labels."""
    profile, trace_sha = load_mppi_trace_profile(TRACE_CFG_PATH, "pilot_full_p23")
    cfg = _compose_nav_config(
        world="corridor", scenario="head_on", humans="orca", include_depth=True
    )
    run = _record_native_episode(
        cfg,
        episode_id="t06_causality",
        seed=90806,
        mppi_seed=190806,
        output_dir=tmp_path / "t06_causal",
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        max_ticks=20,
        include_depth=True,
    )
    assert run["plan_before_exec_ok"] is True

    reader = MPPITraceReader(run["published_path"])
    summary = reader.verify_integrity()
    assert summary["verified"] is True
    assert reader.manifest["candidate_human_labels_generated"] is False

    for rec in reader.plans:
        assert rec["candidate_human_labels_generated"] is False
        assert rec["input_max_sensor_available_time_ns"] is not None
        assert rec["input_max_sensor_available_time_ns"] <= rec["planning_timestamp_ns"]
        assert rec["planning_timestamp_ns"] <= rec["action_apply_timestamp_ns"]
        assert_policy_view_clean(rec, query_time_ns=rec["planning_timestamp_ns"])

    # Negative guards: future sensor timestamp, planning after apply, and non-policy channel rejected.
    world = build_world(cfg)
    mcfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
    )
    sync = CausalSensorSynchronizer(_sync_specs(include_depth=False))
    obs_reader = PolicyObservationReader(
        episode_id="t06_neg",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync,
        calibration=bundle,
    )
    ctrl = MPPIBaselineController(mcfg, bundle)
    ctrl.reset(
        episode_id="t06_neg",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        seed=190806,
    )
    eng = SimulationLifecycle(MuJoCoAdapter())
    try:
        eng.load(cfg)
        obs0 = eng.reset(seed=90806)
        sync.ingest_observation(obs0)
        plan0 = ctrl.plan(obs_reader.build_view(0, tick=0))
    finally:
        eng.close()

    rec_neg = MPPITraceRecorder(episode_id="t06_neg", mppi_config=mcfg, storage_profile=profile)
    with pytest.raises(ContractError, match="causal violation"):
        rec_neg.record_plan(
            replace(
                plan0,
                plan_id="t06_neg:future",
                input_max_sensor_available_time_ns=plan0.planning_timestamp_ns + 1,
            ),
            tick=0,
        )
    with pytest.raises(ContractError, match="action_apply_timestamp_ns"):
        rec_neg.record_plan(
            replace(
                plan0,
                plan_id="t06_neg:late",
                planning_timestamp_ns=50_000_000,
                action_apply_timestamp_ns=0,
            ),
            tick=0,
        )
    with pytest.raises(ContractError, match="policy_observation_only"):
        rec_neg.record_plan(
            replace(plan0, plan_id="t06_neg:gtchan", channel="ground_truth_qa"),
            tick=0,
        )

    _write_evidence(
        "t06_candidate_availability_causality",
        {
            "test": "T06",
            "status": "PASS",
            "ticks_checked": len(reader.plans),
            "plan_recorded_before_execution": run["plan_before_exec_ok"],
            "candidate_human_labels_generated": False,
            "negative_guards_verified": [
                "future_sensor_available_time_rejected",
                "planning_after_apply_rejected",
                "non_policy_channel_rejected",
            ],
        },
    )


def test_t07_storage_ram_io_benchmark_and_atomic_integrity(tmp_path: Path) -> None:
    """T07: Benchmark real disk size, RAM & I/O across pilot_full_p23 vs compact profile + tamper/atomic tests."""
    full_profile, trace_sha = load_mppi_trace_profile(TRACE_CFG_PATH, "pilot_full_p23")
    compact_profile, _ = load_mppi_trace_profile(
        TRACE_CFG_PATH, "compact_training_candidate_provisional"
    )
    # D11-STORAGE addendum (2026-12-06): pilot_full_p23 approved; the provisional compact
    # profile stays unapproved and is deprecated.
    assert full_profile.researcher_approved_for_production is True
    assert compact_profile.researcher_approved_for_production is False
    assert full_profile.unavailable_p23_fields() == ()
    assert compact_profile.unavailable_p23_fields() == ("mppi.sampled_trajectories",)

    cfg = _compose_nav_config(
        world="corridor", scenario="head_on", humans="orca", include_depth=True
    )
    world = build_world(cfg)
    mcfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
        lidar_height_m=float(cfg.robots.lidar_height_m),
        depth_camera_height_m=float(cfg.robots.depth_camera_height_m),
    )

    # Collect 60 real closed-loop native MuJoCo plans & step results once, then benchmark both recorders cleanly.
    sync = CausalSensorSynchronizer(_sync_specs(include_depth=True), retention_ns=1_000_000_000)
    tracker = SensorHumanTracker(
        bundle, TrackerConfig(enabled=True, use_depth_fusion=True, min_confirm_hits=2)
    )
    obs_reader = PolicyObservationReader(
        episode_id="t07_bench",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync,
        calibration=bundle,
        tracker=tracker,
    )
    ctrl = MPPIBaselineController(mcfg, bundle)
    ctrl.reset(
        episode_id="t07_bench",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        seed=190807,
        static_collision=world.scene.collision,
    )
    engine = SimulationLifecycle(
        MuJoCoAdapter(human_motion_enabled=True),
        human_backend=create_human_backend("orca"),
    )
    plans_and_steps: list[tuple[int, Any, Any]] = []
    past_actions: list[ActionSubtick] = []
    try:
        engine.load(cfg)
        obs = engine.reset(seed=90807)
        sync.ingest_observation(obs)
        for tick in range(60):
            t_ns = obs.stamp.timestamp.time_ns
            view = obs_reader.build_view(t_ns, tick=tick, past_actions=past_actions)
            plan = ctrl.plan(view)
            res = engine.step(plan.to_robot_action("robot", tick))
            plans_and_steps.append((tick, plan, res))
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
            if res.terminated or res.truncated:
                break
    finally:
        engine.close()

    n_ticks = len(plans_and_steps)
    assert n_ticks == 60

    bench_results: dict[str, dict[str, Any]] = {}
    published_dirs: dict[str, Path] = {}
    for prof in (full_profile, compact_profile):
        tracemalloc.start()
        t_rec0 = perf_counter()
        recorder = MPPITraceRecorder(
            episode_id=f"t07_{prof.profile_name}",
            mppi_config=mcfg,
            storage_profile=prof,
            trace_config_sha256=trace_sha,
            mppi_seed=190807,
        )
        for tick, plan, res in plans_and_steps:
            recorder.record_plan(plan, tick=tick)
            recorder.record_execution(plan_id=plan.plan_id, step_result=res)
        record_ms = (perf_counter() - t_rec0) * 1000.0

        dest = tmp_path / f"bench_{prof.profile_name}"
        t_pub0 = perf_counter()
        pub_path = recorder.publish(dest)
        publish_ms = (perf_counter() - t_pub0) * 1000.0
        _, peak_ram_bytes = tracemalloc.get_traced_memory()
        tracemalloc.stop()

        # Refuse-overwrite guard on atomic publisher.
        with pytest.raises(FileExistsError):
            recorder.publish(dest)

        t_read0 = perf_counter()
        tr_reader = MPPITraceReader(pub_path)
        ver = tr_reader.verify_integrity()
        read_verify_ms = (perf_counter() - t_read0) * 1000.0
        assert ver["verified"] is True

        dir_bytes = int(ver["directory_disk_bytes"])
        bytes_per_tick = dir_bytes / n_ticks
        est_400_tick_mb = (bytes_per_tick * 400.0) / (1024.0 * 1024.0)
        est_1000_ep_gb = (bytes_per_tick * 400.0 * 1000.0) / (1024.0**3)
        published_dirs[prof.profile_name] = pub_path
        bench_results[prof.profile_name] = {
            "ticks": n_ticks,
            "all_21_p23_fields_present": tr_reader.manifest["storage_profile"][
                "all_21_p23_fields_present"
            ],
            "unavailable_fields": tr_reader.manifest["unavailable_fields"],
            "sampling_policy_version": prof.sampling_policy_version,
            "researcher_approved_for_production": prof.researcher_approved_for_production,
            "directory_disk_bytes": dir_bytes,
            "payload_disk_bytes": int(ver["total_disk_bytes"]),
            "uncompressed_tensor_bytes": int(ver["uncompressed_tensor_bytes"]),
            "compression_ratio": round(
                ver["uncompressed_tensor_bytes"] / max(1, dir_bytes), 3
            ),
            "bytes_per_tick": round(bytes_per_tick, 2),
            "est_400_tick_20s_episode_mb": round(est_400_tick_mb, 3),
            "est_1000_episodes_gb": round(est_1000_ep_gb, 3),
            "file_bytes": {
                k: v["bytes"] for k, v in tr_reader.manifest["files"].items()
            },
            "peak_recorder_ram_mb": round(peak_ram_bytes / (1024.0 * 1024.0), 3),
            "record_60_ticks_ms": round(record_ms, 3),
            "record_per_tick_ms": round(record_ms / n_ticks, 4),
            "publish_ms": round(publish_ms, 3),
            "read_and_verify_ms": round(read_verify_ms, 3),
        }

    # Compact profile must be meaningfully smaller and explicitly declare unavailable P2.3 fields.
    full_b = bench_results["pilot_full_p23"]["directory_disk_bytes"]
    comp_b = bench_results["compact_training_candidate_provisional"]["directory_disk_bytes"]
    assert comp_b < 0.25 * full_b
    assert (
        bench_results["compact_training_candidate_provisional"]["unavailable_fields"]
        == ["mppi.sampled_trajectories"]
    )
    assert (
        bench_results["compact_training_candidate_provisional"][
            "all_21_p23_fields_present"
        ]
        is False
    )

    # SHA-256 tamper detection on both mppi_plans.jsonl and mppi_tensors.npz.
    tamper_plans = tmp_path / "tamper_plans"
    shutil.copytree(published_dirs["pilot_full_p23"], tamper_plans)
    pfile = tamper_plans / "mppi_plans.jsonl"
    raw = bytearray(pfile.read_bytes())
    raw[-2] = ord(" ") if raw[-2] != ord(" ") else ord("\t")
    pfile.write_bytes(bytes(raw))
    with pytest.raises(ContractError, match="SHA-256 mismatch"):
        MPPITraceReader(tamper_plans).verify_integrity()

    tamper_npz = tmp_path / "tamper_npz"
    shutil.copytree(published_dirs["pilot_full_p23"], tamper_npz)
    nfile = tamper_npz / "mppi_tensors.npz"
    nraw = bytearray(nfile.read_bytes())
    nraw[-1] ^= 0x01
    nfile.write_bytes(bytes(nraw))
    with pytest.raises(ContractError, match="SHA-256 mismatch"):
        MPPITraceReader(tamper_npz).verify_integrity()

    _write_evidence(
        "t07_storage_ram_io_benchmark",
        {
            "test": "T07",
            "status": "PASS",
            "trace_config_sha256": trace_sha,
            "mppi_config_sha256": mcfg.config_sha256,
            "profiles": bench_results,
            "compact_vs_full_size_ratio": round(comp_b / full_b, 4),
            "atomic_refuse_overwrite_verified": True,
            "sha256_tamper_detection_verified": ["mppi_plans.jsonl", "mppi_tensors.npz"],
        },
    )


def test_t08_native_closed_loop_trace_and_deterministic_replay(tmp_path: Path) -> None:
    """T08: Native MuJoCo closed-loop P2.3 trace recording & bit-exact deterministic replay."""
    profile, trace_sha = load_mppi_trace_profile(TRACE_CFG_PATH, "pilot_full_p23")
    cfg = _compose_nav_config(
        world="corridor", scenario="head_on", humans="orca", include_depth=True
    )

    run_a = _record_native_episode(
        cfg,
        episode_id="t08_replay_ep",
        seed=90808,
        mppi_seed=190808,
        output_dir=tmp_path / "t08_run_a",
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        max_ticks=40,
        include_depth=True,
    )
    run_b = _record_native_episode(
        cfg,
        episode_id="t08_replay_ep",
        seed=90808,
        mppi_seed=190808,
        output_dir=tmp_path / "t08_run_b",
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        max_ticks=40,
        include_depth=True,
    )

    reader_a = MPPITraceReader(run_a["published_path"])
    reader_b = MPPITraceReader(run_b["published_path"])
    ver_a = reader_a.verify_integrity()
    ver_b = reader_b.verify_integrity()
    assert ver_a["verified"] is True
    assert ver_b["verified"] is True
    assert ver_a["num_plans"] == ver_b["num_plans"] == 40
    assert ver_a["num_executions_joined"] == ver_b["num_executions_joined"] == 40

    # Bit-exact equality of all recorded tensors across independent fresh resets.
    assert set(reader_a.tensors.keys()) == set(reader_b.tensors.keys())
    for key in sorted(reader_a.tensors.keys()):
        assert np.array_equal(
            reader_a.tensors[key], reader_b.tensors[key], equal_nan=True
        ), f"non-deterministic tensor {key!r}"

    # Exact equality of every causal plan field (excluding the wall-clock planning_time_ms and
    # its D20 record_only deadline flag, which flips with host load and never reaches the command).
    telemetry = ("planning_time_ms", "planning_deadline_exceeded")
    for pa, pb in zip(reader_a.plans, reader_b.plans, strict=True):
        pa_clean = {k: v for k, v in pa.items() if k not in telemetry}
        pb_clean = {k: v for k, v in pb.items() if k not in telemetry}
        assert pa_clean == pb_clean

    # Exact equality of every post-execution command join record.
    assert reader_a.executions == reader_b.executions

    # Exact equality of native MuJoCo ground-truth robot & human trajectories.
    gt_a = np.asarray(run_a["gt_robot_poses"], dtype=np.float64)
    gt_b = np.asarray(run_b["gt_robot_poses"], dtype=np.float64)
    h_a = np.asarray(run_a["gt_human_poses"], dtype=np.float64)
    h_b = np.asarray(run_b["gt_human_poses"], dtype=np.float64)
    assert np.array_equal(gt_a, gt_b)
    assert np.array_equal(h_a, h_b)

    robot_travel_m = float(
        sum(
            hypot(gt_a[i + 1, 0] - gt_a[i, 0], gt_a[i + 1, 1] - gt_a[i, 1])
            for i in range(len(gt_a) - 1)
        )
    )
    assert robot_travel_m > 0.5

    _write_evidence(
        "t08_native_trace_replay",
        {
            "test": "T08",
            "status": "PASS",
            "ticks": ver_a["num_plans"],
            "tensors_bit_exact_identical": True,
            "plans_causal_fields_identical": True,
            "execution_joins_identical": True,
            "gt_robot_and_human_poses_bit_exact": True,
            "robot_travel_m": round(robot_travel_m, 4),
            "directory_disk_bytes": ver_a["directory_disk_bytes"],
            "max_cost_sum_err": ver_a["max_cost_sum_err"],
            "max_weight_recomp_err": ver_a["max_weight_recomp_err"],
        },
    )
