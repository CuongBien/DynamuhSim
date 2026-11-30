"""TASK 09.10 test suite: P5 termination, wait-vs-deadlock, interaction events & evaluation.

Covers all Required Tests T01-T10 from ``docs/tasks/dataset/TASK_09_10.md`` on native
MuJoCo with TASK 09.01 catalog geometry/paths, TASK 09.03 GT primitives, active ORCA
humans, ``SimulationLifecycle`` P5 termination rules, and ``evaluate_p5_episode``.
Emits structured JSON verification evidence to ``runs/task_09_10_local/evidence/``.
"""

from __future__ import annotations

import json
from dataclasses import asdict
from itertools import pairwise
from math import dist, hypot, pi
from pathlib import Path
from typing import Any

import pytest
from hydra import compose, initialize_config_dir
from omegaconf import OmegaConf

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.geometry import body_velocity_to_world
from narrow_nav.core.types import Twist2D
from narrow_nav.dataset.ground_truth import extract_gt_tick, load_gt_primitives_config
from narrow_nav.evaluation import (
    analyze_wait_and_deadlock,
    compute_p5_timeout_budget_ns,
    compute_p5_timeout_budgets_ns,
    evaluate_p5_episode,
    goal_distance_satisfied,
    load_p5_protocol_config,
)
from narrow_nav.humans.registry import create_human_backend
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
from narrow_nav.simulation.backend import SimulationError
from narrow_nav.simulation.geometry_inspector import inspect_world
from narrow_nav.simulation.lifecycle import SimulationLifecycle
from narrow_nav.simulation.mujoco.adapter import MuJoCoAdapter
from narrow_nav.simulation.world_builder import build_world

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO_ROOT / "configs"
P5_CFG_PATH = CONFIG_DIR / "evaluation" / "p5_protocol_v1.yaml"
GT_CFG_PATH = CONFIG_DIR / "dataset" / "gt_primitives_v1.yaml"
CATALOG_PATH = REPO_ROOT / "runs" / "task_09_01_local" / "catalog.json"
EVIDENCE_DIR = REPO_ROOT / "runs" / "task_09_10_local" / "evidence"


def _write_evidence(name: str, payload: dict[str, Any]) -> Path:
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    path = EVIDENCE_DIR / f"{name}.json"
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return path


def _compose_p5_config(
    *,
    world: str = "corridor",
    scenario: str = "head_on",
    humans: str = "scripted",
    experiment: str = "p5_dataset",
    extra_overrides: list[str] | None = None,
) -> Any:
    overrides = [
        f"worlds={world}",
        f"scenarios={scenario}",
        f"humans={humans}",
        "robots=mecanum_robot",
        f"experiments={experiment}",
        "simulation.human_visuals=proxy",
        "simulation.observation_sensors=[]",
    ]
    if extra_overrides:
        overrides.extend(extra_overrides)
    with initialize_config_dir(version_base=None, config_dir=str(CONFIG_DIR)):
        return compose(config_name="config", overrides=overrides)


def _trace_row(
    truth: Any,
    clearance: Any,
    *,
    intentional_wait: bool = False,
    safety_override_reason: str | None = None,
) -> dict[str, Any]:
    r = truth.robot
    rv_w = body_velocity_to_world(r.velocity, r.pose)
    return {
        "time_ns": truth.stamp.timestamp.time_ns,
        "robot": {
            "xy": (r.pose.x, r.pose.y),
            "yaw": r.pose.yaw,
            "velocity": (rv_w.linear_x, rv_w.linear_y),
        },
        "humans": {
            h.entity_id: {
                "xy": (h.pose.x, h.pose.y),
                "yaw": h.pose.yaw,
                "velocity": (h.velocity.linear_x, h.velocity.linear_y),
            }
            for h in truth.humans
        },
        "clearance": asdict(clearance) if clearance is not None else None,
        "intentional_wait": intentional_wait,
        "safety_override_reason": safety_override_reason,
    }


def _run_native_schedule(
    cfg: Any,
    *,
    seed: int,
    command_fn: Any,
    human_backend_id: str | None = None,
    max_steps: int = 800,
) -> dict[str, Any]:
    """Run a native MuJoCo episode using ``command_fn(tick, truth) -> (Twist2D, intentional_wait)``."""
    backend = (
        create_human_backend(human_backend_id) if human_backend_id is not None else None
    )
    engine = SimulationLifecycle(
        MuJoCoAdapter(human_motion_enabled=human_backend_id is not None),
        human_backend=backend,
    )
    rows: list[dict[str, Any]] = []
    events: list[dict[str, Any]] = []
    goal_dists: list[float] = []
    world = build_world(cfg)
    goal_xy = (world.scene.robot.goal.x, world.scene.robot.goal.y)
    radii = {
        "robot": float(world.scene.robot.radius_m),
        **{
            h.entity_id: float(cfg.scenarios.human_profile.radius_m)
            for h in world.scene.humans
        },
    }
    goals = {
        "robot": goal_xy,
        **{h.entity_id: (h.goal.x, h.goal.y) for h in world.scene.humans},
    }
    timing = {
        "robot_control_dt_ns": int(cfg.simulation.control_dt_ns),
        "physics_dt_ns": int(cfg.simulation.physics_dt_ns),
    }

    try:
        engine.load(cfg)
        engine.reset(seed=seed)
        truth = engine.get_ground_truth()
        rows.append(_trace_row(truth, engine.get_clearance()))
        goal_dists.append(hypot(truth.robot.pose.x - goal_xy[0], truth.robot.pose.y - goal_xy[1]))
        last_result = None
        for tick in range(max_steps):
            twist, wait_flag = command_fn(tick, truth)
            res = engine.step(
                RobotAction(truth.robot.entity_id, twist, truth.stamp.timestamp)
            )
            last_result = res
            truth = res.ground_truth
            rows.append(_trace_row(truth, res.clearance, intentional_wait=wait_flag))
            goal_dists.append(
                hypot(truth.robot.pose.x - goal_xy[0], truth.robot.pose.y - goal_xy[1])
            )
            for ev in res.contacts:
                events.append(asdict(ev))
            if res.terminated or res.truncated:
                break
        meta = engine.get_metadata()
    finally:
        engine.close()

    return {
        "rows": rows,
        "events": events,
        "goal_dists": goal_dists,
        "end_reason": meta.end_reason,
        "status": meta.status,
        "last_valid_tick": meta.last_valid_tick,
        "terminated": bool(last_result.terminated) if last_result else False,
        "truncated": bool(last_result.truncated) if last_result else False,
        "goals": goals,
        "radii": radii,
        "timing": timing,
        "world": world,
    }


def _load_catalog_case(case_id: str) -> dict[str, Any]:
    cat = json.loads(CATALOG_PATH.read_text(encoding="utf-8"))
    for case in cat["cases"]:
        if case["case_id"] == case_id:
            return case
    raise KeyError(f"catalog case {case_id!r} not found")


def test_t01_p5_goal_success_strict_lt_030_and_full_summary() -> None:
    """T01: Native MuJoCo goal arrival under P5 d < 0.30 m + complete P5 summary with units/denominators."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)
    assert protocol.goal_tolerance_m == pytest.approx(0.30)
    assert protocol.goal_comparison == "strict_lt"
    assert goal_distance_satisfied(0.2999, goal_tolerance_m=0.30, comparison="strict_lt") is True
    assert goal_distance_satisfied(0.3000, goal_tolerance_m=0.30, comparison="strict_lt") is False
    assert goal_distance_satisfied(0.3000, goal_tolerance_m=0.30, comparison="le") is True

    cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "worlds.width_m=2.0",
            "scenarios.robot.initial_pose=[-2.0,-0.4,0.0]",
            "scenarios.robot.goal=[1.0,-0.4]",
            "scenarios.humans.0.initial_pose=[3.5,0.5,-3.14159265]",
            "scenarios.humans.0.goal=[-3.5,0.5]",
        ],
    )
    run = _run_native_schedule(
        cfg,
        seed=91001,
        command_fn=lambda tick, truth: (Twist2D(0.50, 0.0, 0.0), False),
        human_backend_id=None,
        max_steps=200,
    )
    assert run["end_reason"] == "goal_reached"
    assert run["terminated"] is True
    assert run["truncated"] is False
    assert run["goal_dists"][-2] >= 0.30
    assert run["goal_dists"][-1] < 0.30

    ev = evaluate_p5_episode(
        run["rows"],
        run["events"],
        timing=run["timing"],
        end_reason=run["end_reason"],
        infra_valid=True,
        goals=run["goals"],
        radii=run["radii"],
        protocol=protocol,
        shortest_feasible_path_m=3.0,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
    )
    s = ev["evaluation_summary"]
    assert s["success"] == 1
    assert s["standard_success"] == 1
    assert s["delayed_success"] == 0
    assert s["collisions"] == 0
    assert s["wall_collisions_wc"] == 0
    assert s["static_obstacle_collisions_sc"] == 0
    assert s["sc_definition_status"] == "approved_sc_static_obstacle_collision_v1"
    assert s["human_collisions_hc"] == 0
    assert s["stl_value"] is None
    assert s["timeout"] == 0
    assert s["soft_timeout_exceeded"] == 0
    assert s["deadlock_fp_effective"] == 0
    assert "deadlock_fp_p5_literal" not in s
    assert "other_actor_collisions_ac" not in s
    assert s["outcome_label"] == "SUCCESS"
    assert s["result"] == "PASS"
    assert ev["mission_outcome"] == "TASK_SUCCESS"
    assert ev["p5_outcome_label"] == "SUCCESS"
    assert ev["data_validity_status"] == "VALID_KEEP_FOR_DATASET"
    assert ev["quality_metrics"]["spl"]["unit"] == "ratio"
    assert ev["quality_metrics"]["motion"]["acceleration_mps2"]["unit"] == "m/s^2"
    assert ev["quality_metrics"]["motion"]["jerk_vector_mps3"]["unit"] == "m/s^3"
    assert ev["quality_metrics"]["social"]["psc"]["denominator_ticks"] == len(run["rows"]) - 1
    assert ev["quality_metrics"]["social"]["psc"]["threshold_m"] == pytest.approx(0.45)
    assert ev["quality_metrics"]["social"]["psc"]["is_pass_fail_gate"] is False
    assert s["dh_min_m"] == pytest.approx(s["min_human_center_distance_m"], abs=1e-12)
    assert len(
        ev["quality_metrics"]["social"]["raw_distances"]["per_tick_min_footprint_distance_m"]
    ) == len(run["rows"]) - 1

    _write_evidence(
        "t01_p5_goal_success",
        {
            "test": "T01",
            "status": "PASS",
            "protocol_sha256": protocol.config_sha256,
            "penultimate_goal_dist_m": round(run["goal_dists"][-2], 6),
            "final_goal_dist_m": round(run["goal_dists"][-1], 6),
            "evaluation_summary": s,
            "mission_outcome": ev["mission_outcome"],
            "data_validity_status": ev["data_validity_status"],
        },
    )


def test_t02_wall_and_human_collision_at_substep() -> None:
    """T02: Native MuJoCo wall (WC) and human (HC) collisions detected at 2 ms substep & kept as valid data."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)

    # (a) Wall collision (WC)
    wall_cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "worlds.width_m=1.2",
            "scenarios.robot.initial_pose=[-2.0,0.0,0.0]",
            "scenarios.robot.goal=[2.0,0.0]",
            "scenarios.humans.0.initial_pose=[3.5,0.0,-3.14159265]",
        ],
    )
    run_wc = _run_native_schedule(
        wall_cfg,
        seed=91002,
        command_fn=lambda tick, truth: (Twist2D(0.0, 0.45, 0.0), False),
        max_steps=80,
    )
    assert run_wc["end_reason"] == "robot_contact"
    assert run_wc["terminated"] is True
    ev_wc = evaluate_p5_episode(
        run_wc["rows"],
        run_wc["events"],
        timing=run_wc["timing"],
        end_reason=run_wc["end_reason"],
        infra_valid=True,
        goals=run_wc["goals"],
        radii=run_wc["radii"],
        protocol=protocol,
        shortest_feasible_path_m=4.0,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
    )
    assert ev_wc["evaluation_summary"]["wall_collisions_wc"] >= 1
    assert ev_wc["evaluation_summary"]["static_obstacle_collisions_sc"] == 0
    assert ev_wc["evaluation_summary"]["human_collisions_hc"] == 0
    assert ev_wc["evaluation_summary"]["collisions"] == (
        ev_wc["evaluation_summary"]["wall_collisions_wc"]
        + ev_wc["evaluation_summary"]["static_obstacle_collisions_sc"]
        + ev_wc["evaluation_summary"]["human_collisions_hc"]
    )
    assert ev_wc["evaluation_summary"]["success"] == 0
    assert ev_wc["contacts"]["substep_samples"]["robot_wall"] >= 1
    assert ev_wc["contacts"]["substep_samples"]["robot_static_obstacle"] == 0
    assert ev_wc["termination"]["first_robot_contact_substep_time_ns"] is not None
    assert ev_wc["mission_outcome"] == "POLICY_SAFETY_FAILURE"
    assert ev_wc["p5_outcome_label"] == "COLLISION"
    assert ev_wc["data_validity_status"] == "VALID_KEEP_FOR_DATASET"

    # (b) Static Obstacle Collision (SC) on authored arena_dataset hitting static_cylinder_b
    sc_cfg = _compose_p5_config(
        world="arena_dataset",
        scenario="arena_dataset",
        humans="scripted",
        extra_overrides=[
            "scenarios.robot.initial_pose=[-9.3,-2.2,0.0]",
        ],
    )
    run_sc = _run_native_schedule(
        sc_cfg,
        seed=91022,
        command_fn=lambda tick, truth: (Twist2D(0.65, 0.0, 0.0), False),
        max_steps=80,
    )
    assert run_sc["end_reason"] == "robot_contact"
    assert run_sc["terminated"] is True
    ev_sc = evaluate_p5_episode(
        run_sc["rows"],
        run_sc["events"],
        timing=run_sc["timing"],
        end_reason=run_sc["end_reason"],
        infra_valid=True,
        goals=run_sc["goals"],
        radii=run_sc["radii"],
        protocol=protocol,
        shortest_feasible_path_m=4.0,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
    )
    assert ev_sc["evaluation_summary"]["static_obstacle_collisions_sc"] >= 1
    assert ev_sc["evaluation_summary"]["wall_collisions_wc"] == 0
    assert ev_sc["evaluation_summary"]["human_collisions_hc"] == 0
    assert ev_sc["evaluation_summary"]["collisions"] == (
        ev_sc["evaluation_summary"]["wall_collisions_wc"]
        + ev_sc["evaluation_summary"]["static_obstacle_collisions_sc"]
        + ev_sc["evaluation_summary"]["human_collisions_hc"]
    )
    assert ev_sc["evaluation_summary"]["success"] == 0
    assert ev_sc["contacts"]["substep_samples"]["robot_static_obstacle"] >= 1
    assert ev_sc["contacts"]["substep_samples"]["robot_wall"] == 0
    assert ev_sc["mission_outcome"] == "POLICY_SAFETY_FAILURE"
    assert ev_sc["p5_outcome_label"] == "COLLISION"
    assert ev_sc["data_validity_status"] == "VALID_KEEP_FOR_DATASET"

    # (c) Human collision (HC)
    hum_cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "worlds.width_m=2.0",
            "scenarios.robot.initial_pose=[-2.0,0.0,0.0]",
            "scenarios.robot.goal=[2.0,0.0]",
            "scenarios.humans.0.initial_pose=[-1.1,0.0,-3.14159265]",
            "scenarios.humans.0.goal=[-3.0,0.0]",
        ],
    )
    run_hc = _run_native_schedule(
        hum_cfg,
        seed=91003,
        command_fn=lambda tick, truth: (Twist2D(0.55, 0.0, 0.0), False),
        max_steps=80,
    )
    assert run_hc["end_reason"] == "robot_contact"
    assert run_hc["terminated"] is True
    ev_hc = evaluate_p5_episode(
        run_hc["rows"],
        run_hc["events"],
        timing=run_hc["timing"],
        end_reason=run_hc["end_reason"],
        infra_valid=True,
        goals=run_hc["goals"],
        radii=run_hc["radii"],
        protocol=protocol,
        shortest_feasible_path_m=4.0,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
    )
    assert ev_hc["evaluation_summary"]["human_collisions_hc"] >= 1
    assert ev_hc["evaluation_summary"]["wall_collisions_wc"] == 0
    assert ev_hc["evaluation_summary"]["static_obstacle_collisions_sc"] == 0
    assert ev_hc["evaluation_summary"]["collisions"] == (
        ev_hc["evaluation_summary"]["wall_collisions_wc"]
        + ev_hc["evaluation_summary"]["static_obstacle_collisions_sc"]
        + ev_hc["evaluation_summary"]["human_collisions_hc"]
    )
    assert ev_hc["evaluation_summary"]["success"] == 0
    assert ev_hc["contacts"]["substep_samples"]["robot_human"] >= 1
    assert ev_hc["mission_outcome"] == "POLICY_SAFETY_FAILURE"
    assert ev_hc["data_validity_status"] == "VALID_KEEP_FOR_DATASET"

    _write_evidence(
        "t02_substep_wall_human_collisions",
        {
            "test": "T02",
            "status": "PASS",
            "formula": "C = WC + SC + HC",
            "wall_collision": {
                "end_reason": run_wc["end_reason"],
                "wc_episodes": ev_wc["evaluation_summary"]["wall_collisions_wc"],
                "sc_episodes": ev_wc["evaluation_summary"]["static_obstacle_collisions_sc"],
                "wc_substep_samples": ev_wc["contacts"]["substep_samples"]["robot_wall"],
                "first_contact_time_ns": ev_wc["termination"][
                    "first_robot_contact_substep_time_ns"
                ],
                "tick_end_time_ns": run_wc["rows"][-1]["time_ns"],
                "data_validity_status": ev_wc["data_validity_status"],
            },
            "static_obstacle_collision": {
                "end_reason": run_sc["end_reason"],
                "wc_episodes": ev_sc["evaluation_summary"]["wall_collisions_wc"],
                "sc_episodes": ev_sc["evaluation_summary"]["static_obstacle_collisions_sc"],
                "sc_substep_samples": ev_sc["contacts"]["substep_samples"][
                    "robot_static_obstacle"
                ],
                "first_contact_time_ns": ev_sc["termination"][
                    "first_robot_contact_substep_time_ns"
                ],
                "tick_end_time_ns": run_sc["rows"][-1]["time_ns"],
                "data_validity_status": ev_sc["data_validity_status"],
            },
            "human_collision": {
                "end_reason": run_hc["end_reason"],
                "hc_episodes": ev_hc["evaluation_summary"]["human_collisions_hc"],
                "hc_substep_samples": ev_hc["contacts"]["substep_samples"]["robot_human"],
                "first_contact_time_ns": ev_hc["termination"][
                    "first_robot_contact_substep_time_ns"
                ],
                "tick_end_time_ns": run_hc["rows"][-1]["time_ns"],
                "data_validity_status": ev_hc["data_validity_status"],
            },
        },
    )


def test_t03_collision_and_goal_same_tick_precedence() -> None:
    """T03: When contact and goal arrival happen in the same tick, collision ALWAYS blocks S=1."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)

    # Robot starts at x=-3.0, goal at x=-2.50 (d_goal < 0.30 begins at x > -2.80).
    # Stationary human sits at x=-2.43 so robot front hits human near x=-2.80 in the SAME tick!
    cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "worlds.width_m=2.0",
            "scenarios.robot.initial_pose=[-3.0,0.0,0.0]",
            "scenarios.robot.goal=[-2.50,0.0]",
            "scenarios.humans.0.initial_pose=[-2.42,0.0,-3.14159265]",
            "scenarios.humans.0.goal=[-3.5,0.0]",
        ],
    )
    run = _run_native_schedule(
        cfg,
        seed=91004,
        command_fn=lambda tick, truth: (Twist2D(0.60, 0.0, 0.0), False),
        max_steps=40,
    )
    # Verify BOTH contact happened AND final pose is inside goal region (< 0.30 m)!
    assert run["end_reason"] == "robot_contact"
    assert len(run["events"]) >= 1
    assert run["goal_dists"][-1] < 0.30

    ev = evaluate_p5_episode(
        run["rows"],
        run["events"],
        timing=run["timing"],
        end_reason=run["end_reason"],
        infra_valid=True,
        goals=run["goals"],
        radii=run["radii"],
        protocol=protocol,
        shortest_feasible_path_m=0.50,
    )
    assert ev["termination"]["within_goal_region"] is True
    assert ev["termination"]["collision_precedence_triggered"] is True
    assert ev["evaluation_summary"]["success"] == 0
    assert ev["evaluation_summary"]["collisions"] >= 1
    assert ev["evaluation_summary"]["result"] == "FAIL"
    assert ev["mission_outcome"] == "POLICY_SAFETY_FAILURE"

    # Defense-in-depth: even if caller mistakenly passes end_reason="goal_reached" with contacts,
    # evaluator MUST still reject unsafe success!
    ev_def = evaluate_p5_episode(
        run["rows"],
        run["events"],
        timing=run["timing"],
        end_reason="goal_reached",
        infra_valid=True,
        goals=run["goals"],
        radii=run["radii"],
        protocol=protocol,
        shortest_feasible_path_m=0.50,
    )
    assert ev_def["evaluation_summary"]["success"] == 0
    assert ev_def["mission_outcome"] == "POLICY_SAFETY_FAILURE"
    assert ev_def["evaluation_summary"]["result"] == "FAIL"

    _write_evidence(
        "t03_collision_goal_precedence",
        {
            "test": "T03",
            "status": "PASS",
            "native_end_reason": run["end_reason"],
            "final_goal_dist_m": round(run["goal_dists"][-1], 6),
            "within_goal_region": ev["termination"]["within_goal_region"],
            "collision_precedence_triggered": ev["termination"][
                "collision_precedence_triggered"
            ],
            "substep_contact_count": len(run["events"]),
            "success_flag": ev["evaluation_summary"]["success"],
            "defense_in_depth_success_flag": ev_def["evaluation_summary"]["success"],
            "mission_outcome": ev["mission_outcome"],
        },
    )


def test_t04_timeout_budget_calculation_and_termination() -> None:
    """T04 (D14): Fixed v_ref=0.35 m/s with Soft (alpha=2.0) & Hard (alpha=3.0) timeouts -> SUCCESS / DELAYED_SUCCESS / TIMEOUT."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)
    assert protocol.timeout_reference_speed_mps == pytest.approx(0.35)
    assert protocol.timeout_reference_speed_mode == "fixed_nominal"
    assert protocol.soft_timeout_factor == pytest.approx(2.0)
    assert protocol.hard_timeout_factor == pytest.approx(3.0)

    budgets_6m = compute_p5_timeout_budgets_ns(
        6.0,
        reference_speed_mps=0.35,
        soft_timeout_factor=2.0,
        hard_timeout_factor=3.0,
        control_dt_ns=50_000_000,
    )
    assert budgets_6m["soft_max_ticks"] == 686 and budgets_6m["soft_duration_ns"] == 34_300_000_000
    assert budgets_6m["hard_max_ticks"] == 1029 and budgets_6m["hard_duration_ns"] == 51_450_000_000

    # Short 1.05 m path -> nominal T_nom = 3.0 s -> T_soft (2.0x) = 6.0 s (120 ticks), T_hard (3.0x) = 9.0 s (180 ticks).
    budgets_short = compute_p5_timeout_budgets_ns(
        1.05,
        reference_speed_mps=0.35,
        soft_timeout_factor=2.0,
        hard_timeout_factor=3.0,
        control_dt_ns=50_000_000,
    )
    assert budgets_short["soft_duration_ns"] == 6_000_000_000
    assert budgets_short["hard_duration_ns"] == 9_000_000_000

    base_overrides = [
        f"experiments.duration_ns={budgets_short['hard_duration_ns']}",
        "experiments.terminate_on_deadlock=false",
        "scenarios.robot.initial_pose=[-2.0,-0.4,0.0]",
        "scenarios.robot.goal=[-0.95,-0.4]",
        "scenarios.humans.0.initial_pose=[3.5,0.5,-3.14159265]",
    ]

    # (a) SUCCESS: reaches goal at ~2.2 s <= T_soft (6.0 s)
    cfg_fast = _compose_p5_config(
        world="corridor", scenario="head_on", humans="scripted", extra_overrides=base_overrides
    )
    run_fast = _run_native_schedule(
        cfg_fast,
        seed=910051,
        command_fn=lambda tick, truth: (Twist2D(0.45, 0.0, 0.0), False),
        max_steps=200,
    )
    assert run_fast["end_reason"] == "goal_reached"
    ev_fast = evaluate_p5_episode(
        run_fast["rows"],
        run_fast["events"],
        timing=run_fast["timing"],
        end_reason=run_fast["end_reason"],
        infra_valid=True,
        goals=run_fast["goals"],
        radii=run_fast["radii"],
        protocol=protocol,
        shortest_feasible_path_m=1.05,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
    )
    assert ev_fast["evaluation_summary"]["success"] == 1
    assert ev_fast["evaluation_summary"]["standard_success"] == 1
    assert ev_fast["evaluation_summary"]["delayed_success"] == 0
    assert ev_fast["evaluation_summary"]["soft_timeout_exceeded"] == 0
    assert ev_fast["evaluation_summary"]["timeout"] == 0
    assert ev_fast["mission_outcome"] == "TASK_SUCCESS"
    assert ev_fast["p5_outcome_label"] == "SUCCESS"

    # (b) DELAYED_SUCCESS: steady slow advance reaches goal at ~7.2 s (T_soft 6.0 s < t <= T_hard 9.0 s)
    run_delayed = _run_native_schedule(
        cfg_fast,
        seed=910052,
        command_fn=lambda tick, truth: (Twist2D(0.11, 0.0, 0.0), False),
        max_steps=200,
    )
    assert run_delayed["end_reason"] == "goal_reached"
    assert budgets_short["soft_duration_ns"] < run_delayed["rows"][-1]["time_ns"] <= budgets_short["hard_duration_ns"]
    ev_delayed = evaluate_p5_episode(
        run_delayed["rows"],
        run_delayed["events"],
        timing=run_delayed["timing"],
        end_reason=run_delayed["end_reason"],
        infra_valid=True,
        goals=run_delayed["goals"],
        radii=run_delayed["radii"],
        protocol=protocol,
        shortest_feasible_path_m=1.05,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
    )
    assert ev_delayed["evaluation_summary"]["success"] == 1
    assert ev_delayed["evaluation_summary"]["standard_success"] == 0
    assert ev_delayed["evaluation_summary"]["delayed_success"] == 1
    assert ev_delayed["evaluation_summary"]["soft_timeout_exceeded"] == 1
    assert ev_delayed["evaluation_summary"]["timeout"] == 0
    assert ev_delayed["evaluation_summary"]["deadlock_fp_effective"] == 0
    assert ev_delayed["mission_outcome"] == "TASK_DELAYED_SUCCESS"
    assert ev_delayed["p5_outcome_label"] == "DELAYED_SUCCESS"
    assert ev_delayed["evaluation_summary"]["result"] == "DELAYED_SUCCESS"

    # (c) TIMEOUT: hard timeout hit before reaching goal (moving steadily -> no deadlock)
    budget_ns, budget_ticks = compute_p5_timeout_budget_ns(
        0.35, reference_speed_mps=0.35, timeout_factor=3.0, control_dt_ns=50_000_000
    )
    assert budget_ticks == 60 and budget_ns == 3_000_000_000
    cfg_to = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            f"experiments.duration_ns={budget_ns}",
            "scenarios.robot.initial_pose=[-3.0,-0.4,0.0]",
            "scenarios.robot.goal=[3.0,-0.4]",
            "scenarios.humans.0.initial_pose=[3.5,0.5,-3.14159265]",
        ],
    )
    run_to = _run_native_schedule(
        cfg_to,
        seed=91005,
        command_fn=lambda tick, truth: (Twist2D(0.25, 0.0, 0.0), False),
        max_steps=100,
    )
    assert run_to["end_reason"] == "time_budget"
    assert run_to["truncated"] is True
    assert run_to["terminated"] is False
    assert run_to["last_valid_tick"] == budget_ticks

    ev_to = evaluate_p5_episode(
        run_to["rows"],
        run_to["events"],
        timing=run_to["timing"],
        end_reason=run_to["end_reason"],
        infra_valid=True,
        goals=run_to["goals"],
        radii=run_to["radii"],
        protocol=protocol,
        shortest_feasible_path_m=6.0,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
    )
    s = ev_to["evaluation_summary"]
    assert s["timeout"] == 1
    assert s["success"] == 0
    assert s["standard_success"] == 0
    assert s["delayed_success"] == 0
    assert s["collisions"] == 0
    assert s["deadlock_fp_effective"] == 0
    assert ev_to["mission_outcome"] == "POLICY_TIMEOUT_FAILURE"
    assert ev_to["p5_outcome_label"] == "TIMEOUT"
    assert ev_to["data_validity_status"] == "VALID_KEEP_FOR_DATASET"

    _write_evidence(
        "t04_timeout_budget",
        {
            "test": "T04",
            "status": "PASS",
            "reference_speed_mps": protocol.timeout_reference_speed_mps,
            "budgets_6m": budgets_6m,
            "budgets_105m": budgets_short,
            "success_case": {
                "duration_s": ev_fast["termination"]["simulated_duration_s"],
                "outcome_label": ev_fast["p5_outcome_label"],
                "mission_outcome": ev_fast["mission_outcome"],
            },
            "delayed_success_case": {
                "duration_s": ev_delayed["termination"]["simulated_duration_s"],
                "outcome_label": ev_delayed["p5_outcome_label"],
                "mission_outcome": ev_delayed["mission_outcome"],
            },
            "timeout_case": {
                "duration_s": ev_to["termination"]["simulated_duration_s"],
                "outcome_label": ev_to["p5_outcome_label"],
                "mission_outcome": ev_to["mission_outcome"],
                "data_validity_status": ev_to["data_validity_status"],
            },
        },
    )


def test_t05_intentional_wait_doorway_and_group_then_resume() -> None:
    """T05 (D15a): Long (>13 s, >4.5 m) intentional_wait & temporary_blockage resolved safely -> NOT deadlock."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)

    # (a) Native ND doorway w=0.90 m from TASK 09.01 catalog with slow ORCA pedestrian starting >4.5 m away!
    # Robot yields for 13.5 s (> 12.0 s old cap and > 5.0 s old rule, starting > 4.5 m away > 4.0 m old radius)
    # while pedestrian traverses doorway, then drives smoothly to goal -> DELAYED_SUCCESS (NOT deadlock!).
    nd_case = _load_catalog_case("nd_doorway_wait_w090")
    nd_cfg = OmegaConf.create(nd_case["base_runtime_config"])
    nd_cfg.humans = OmegaConf.create(nd_case["backend_configs"]["orca"])
    nd_cfg.humans.speed_mps = 0.25
    nd_cfg.experiments.goal_tolerance_m = 0.30
    nd_cfg.experiments.goal_strict_inequality = True
    nd_cfg.experiments.terminate_on_deadlock = True
    nd_cfg.experiments.deadlock_progress_window_s = 3.0
    nd_cfg.experiments.deadlock_progress_eps_m = 0.05
    nd_cfg.experiments.deadlock_escalation_s = 5.0
    nd_cfg.experiments.human_moving_speed_mps = 0.05
    nd_cfg.experiments.conflict_ttc_horizon_s = 8.0
    nd_cfg.experiments.path_conflict_margin_m = 0.60
    nd_cfg.experiments.immediate_block_clearance_m = 0.60
    nd_budgets = compute_p5_timeout_budgets_ns(
        float(nd_case["shortest_feasible_path_m"]),
        reference_speed_mps=protocol.timeout_reference_speed_mps,
        soft_timeout_factor=protocol.soft_timeout_factor,
        hard_timeout_factor=protocol.hard_timeout_factor,
        control_dt_ns=50_000_000,
    )
    nd_cfg.experiments.duration_ns = nd_budgets["hard_duration_ns"]

    goal_nd = (
        float(nd_cfg.scenarios.robot.goal[0]),
        float(nd_cfg.scenarios.robot.goal[1]),
    )

    def _nd_long_wait_then_go(tick: int, truth: Any) -> tuple[Twist2D, bool]:
        # Wait until pedestrian has cleanly passed past x = -2.1 m (takes >15 s at 0.25 m/s!).
        hx = truth.humans[0].pose.x
        if hx > -2.1:
            return Twist2D(0.0, 0.0, 0.0), True
        rx, ry = truth.robot.pose.x, truth.robot.pose.y
        if rx < 0.4 and abs(ry) > 0.05:
            vy = max(-0.35, min(0.35, -1.2 * ry))
            return Twist2D(0.15, vy, 0.0), False
        dx, dy = goal_nd[0] - rx, goal_nd[1] - ry
        d = hypot(dx, dy)
        if d < 1e-6:
            return Twist2D(0.0, 0.0, 0.0), False
        spd = min(0.45, max(0.20, d))
        return Twist2D(spd * dx / d, spd * dy / d, 0.0), False

    run_nd = _run_native_schedule(
        nd_cfg,
        seed=91006,
        command_fn=_nd_long_wait_then_go,
        human_backend_id="orca",
        max_steps=nd_budgets["hard_max_ticks"],
    )
    init_sep_m = hypot(
        run_nd["rows"][0]["humans"]["human_01"]["xy"][0] - run_nd["rows"][0]["robot"]["xy"][0],
        run_nd["rows"][0]["humans"]["human_01"]["xy"][1] - run_nd["rows"][0]["robot"]["xy"][1],
    )
    assert init_sep_m > 4.5  # Proves no 4.0 m cutoff!
    assert run_nd["end_reason"] == "goal_reached"
    assert len(run_nd["events"]) == 0

    ev_nd = evaluate_p5_episode(
        run_nd["rows"],
        run_nd["events"],
        timing=run_nd["timing"],
        end_reason=run_nd["end_reason"],
        infra_valid=True,
        goals=run_nd["goals"],
        radii=run_nd["radii"],
        protocol=protocol,
        shortest_feasible_path_m=float(nd_case["shortest_feasible_path_m"]),
        scene_feasibility_status="TEMPORALLY_FEASIBLE",
        collision=run_nd["world"].scene.collision,
    )
    assert ev_nd["wait_and_deadlock"]["observed_stall_s"] > 12.5
    assert ev_nd["wait_and_deadlock"]["intentional_wait_s"] > 12.5  # Proves NO 12.0 s cap!
    assert ev_nd["evaluation_summary"]["deadlock_fp_effective"] == 0
    assert ev_nd["evaluation_summary"]["success"] == 1
    assert ev_nd["p5_outcome_label"] in ("SUCCESS", "DELAYED_SUCCESS")
    assert any(
        w["state"] == "intentional_wait" and w["resumed_progress"] is True
        for w in ev_nd["wait_and_deadlock"]["state_events"]
    )

    # (b) Native MG small group (5 active ORCA pedestrians): yield >5.0 s as group streams past, then resume.
    mg_case = _load_catalog_case("mg_small_group_w210")
    mg_cfg = OmegaConf.create(mg_case["base_runtime_config"])
    mg_cfg.humans = OmegaConf.create(mg_case["backend_configs"]["orca"])
    mg_cfg.experiments.goal_tolerance_m = 0.30
    mg_cfg.experiments.goal_strict_inequality = True
    mg_cfg.experiments.terminate_on_deadlock = True
    mg_cfg.experiments.duration_ns = 15_000_000_000

    def _mg_yield_then_resume(tick: int, truth: Any) -> tuple[Twist2D, bool]:
        if tick < 112:  # Yield 5.60 s while the 5-person group streams past
            return Twist2D(0.0, 0.0, 0.0), True
        return Twist2D(0.45, 0.0, 0.0), False

    run_mg = _run_native_schedule(
        mg_cfg,
        seed=91007,
        command_fn=_mg_yield_then_resume,
        human_backend_id="orca",
        max_steps=160,
    )
    assert run_mg["end_reason"] is None  # did NOT prematurely trigger deadlock_freezing!
    mg_wait = analyze_wait_and_deadlock(
        run_mg["rows"],
        robot_goal_xy=run_mg["goals"]["robot"],
        dt_s=0.05,
        config=protocol,
        radii=run_mg["radii"],
        collision=run_mg["world"].scene.collision,
    )
    assert mg_wait["observed_stall_s"] > 5.0
    assert mg_wait["intentional_wait_s"] >= 4.5
    assert mg_wait["fp_effective_deadlock"] == 0
    assert mg_wait["is_deadlock"] is False

    # (c) Temporary blockage that resolves before deadlock -> robot finishes safely -> NOT deadlock!
    temp_rows = []
    # Ticks 0..60 (3.0 s): human stationary directly in front blocking path -> temporary_blockage
    for i in range(61):
        temp_rows.append(
            {
                "time_ns": i * 50_000_000,
                "robot": {"xy": (-1.5, 0.0), "yaw": 0.0, "velocity": (0.0, 0.0)},
                "humans": {
                    "human_01": {"xy": (-0.85, 0.0), "yaw": pi, "velocity": (0.0, 0.0)}
                },
                "clearance": {
                    "robot_wall_m": 0.6,
                    "robot_human_m": 0.22,
                    "human_wall_m": 0.6,
                    "human_human_m": None,
                },
                "intentional_wait": True,
                "safe_action_available": False,
            }
        )
    # Ticks 61..120 (3.0 s): human moves aside, robot drives smoothly to goal (x=+0.5)
    for k in range(1, 61):
        i = 60 + k
        rx = -1.5 + (2.0 * k / 60.0)
        temp_rows.append(
            {
                "time_ns": i * 50_000_000,
                "robot": {"xy": (rx, 0.0), "yaw": 0.0, "velocity": (0.65, 0.0)},
                "humans": {
                    "human_01": {"xy": (-0.85, 1.2), "yaw": pi / 2.0, "velocity": (0.0, 0.5)}
                },
                "clearance": {
                    "robot_wall_m": 0.6,
                    "robot_human_m": 1.0,
                    "human_wall_m": 0.6,
                    "human_human_m": None,
                },
                "intentional_wait": False,
                "safe_action_available": True,
            }
        )
    ev_temp = evaluate_p5_episode(
        temp_rows,
        [],
        timing={"robot_control_dt_ns": 50_000_000, "physics_dt_ns": 2_000_000},
        end_reason="goal_reached",
        infra_valid=True,
        goals={"robot": (0.5, 0.0), "human_01": (-0.85, 2.0)},
        radii={"robot": 0.18, "human_01": 0.25},
        protocol=protocol,
        shortest_feasible_path_m=2.0,
        scene_feasibility_status="TEMPORALLY_FEASIBLE",
    )
    assert ev_temp["wait_and_deadlock"]["temporary_blockage_s"] >= 2.5
    assert ev_temp["evaluation_summary"]["deadlock_fp_effective"] == 0
    assert ev_temp["evaluation_summary"]["success"] == 1
    assert ev_temp["p5_outcome_label"] in ("SUCCESS", "DELAYED_SUCCESS")

    _write_evidence(
        "t05_intentional_wait_vs_deadlock",
        {
            "test": "T05",
            "status": "PASS",
            "nd_doorway_w090_long_wait": {
                "initial_human_robot_distance_m": round(init_sep_m, 4),
                "end_reason": run_nd["end_reason"],
                "observed_stall_s": ev_nd["wait_and_deadlock"]["observed_stall_s"],
                "intentional_wait_s": ev_nd["wait_and_deadlock"]["intentional_wait_s"],
                "fp_effective_deadlock": ev_nd["evaluation_summary"]["deadlock_fp_effective"],
                "outcome_label": ev_nd["p5_outcome_label"],
                "state_durations_s": ev_nd["wait_and_deadlock"]["state_durations_s"],
            },
            "mg_small_group_w210": {
                "observed_stall_s": mg_wait["observed_stall_s"],
                "intentional_wait_s": mg_wait["intentional_wait_s"],
                "fp_effective_deadlock": mg_wait["fp_effective_deadlock"],
                "state_durations_s": mg_wait["state_durations_s"],
            },
            "temporary_blockage_resolved": {
                "temporary_blockage_s": ev_temp["wait_and_deadlock"]["temporary_blockage_s"],
                "fp_effective_deadlock": ev_temp["evaluation_summary"]["deadlock_fp_effective"],
                "outcome_label": ev_temp["p5_outcome_label"],
            },
        },
    )


def test_t06_true_deadlock_detection_and_online_termination() -> None:
    """T06 (D15a): Stagnation, mutual standoff, and oscillation deadlock vs standing still during active clearing."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)
    gt_cfg = load_gt_primitives_config(GT_CFG_PATH)

    # (a) Stagnation -> stagnation_deadlock: open path + NO human conflict + safe action exists + zero progress.
    stuck_cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "experiments.terminate_on_deadlock=true",
            "scenarios.robot.initial_pose=[-3.0,0.0,0.0]",
            "scenarios.robot.goal=[1.0,0.0]",
            "scenarios.humans.0.initial_pose=[3.5,0.5,-3.14159265]",
        ],
    )
    run_stuck = _run_native_schedule(
        stuck_cfg,
        seed=91008,
        command_fn=lambda tick, truth: (Twist2D(0.0, 0.0, 0.0), False),
        max_steps=200,
    )
    assert run_stuck["end_reason"] == "deadlock_freezing"
    assert run_stuck["terminated"] is True
    assert run_stuck["last_valid_tick"] == 100

    ev_stuck = evaluate_p5_episode(
        run_stuck["rows"],
        run_stuck["events"],
        timing=run_stuck["timing"],
        end_reason=run_stuck["end_reason"],
        infra_valid=True,
        goals=run_stuck["goals"],
        radii=run_stuck["radii"],
        protocol=protocol,
        shortest_feasible_path_m=4.0,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
        collision=run_stuck["world"].scene.collision,
    )
    assert ev_stuck["evaluation_summary"]["deadlock_fp_effective"] == 1
    assert ev_stuck["wait_and_deadlock"]["stagnation_s"] > 4.0
    assert ev_stuck["wait_and_deadlock"]["deadlock_type"] == "stagnation_deadlock"
    assert ev_stuck["mission_outcome"] == "POLICY_DEADLOCK_FAILURE"
    assert ev_stuck["p5_outcome_label"] == "DEADLOCK"
    assert ev_stuck["data_validity_status"] == "VALID_KEEP_FOR_DATASET"

    # Verify integration with TASK 09.03 extract_gt_tick(deadlock_state=...).
    eng_gt = SimulationLifecycle(MuJoCoAdapter())
    try:
        eng_gt.load(stuck_cfg)
        eng_gt.reset(seed=91008)
        gt_tick = extract_gt_tick(
            eng_gt.get_ground_truth(),
            run_stuck["world"].scene.collision,
            gt_config=gt_cfg,
            robot_radius_m=0.18,
            human_radius_m=0.25,
            backend_id="scripted",
            deadlock_state={
                **ev_stuck["wait_and_deadlock"]["per_tick_states"][-1],
                "deadlock_type": ev_stuck["wait_and_deadlock"]["deadlock_type"],
            },
        )
    finally:
        eng_gt.close()
    assert gt_tick["gt_interaction_events"]["is_deadlock"] is True
    assert gt_tick["gt_interaction_events"]["deadlock_type"] == "stagnation_deadlock"

    # (b) Mutual standoff deadlock: robot & stationary blocking human in corridor both v=0.
    standoff_cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "experiments.terminate_on_deadlock=true",
            "scenarios.robot.initial_pose=[-2.0,0.0,0.0]",
            "scenarios.robot.goal=[2.0,0.0]",
            "scenarios.humans.0.initial_pose=[-1.1,0.0,-3.14159265]",
        ],
    )
    run_standoff = _run_native_schedule(
        standoff_cfg,
        seed=91009,
        command_fn=lambda tick, truth: (Twist2D(0.0, 0.0, 0.0), True),
        max_steps=200,
    )
    assert run_standoff["end_reason"] == "deadlock_freezing"
    assert run_standoff["last_valid_tick"] == 100
    ev_standoff = evaluate_p5_episode(
        run_standoff["rows"],
        run_standoff["events"],
        timing=run_standoff["timing"],
        end_reason=run_standoff["end_reason"],
        infra_valid=True,
        goals=run_standoff["goals"],
        radii=run_standoff["radii"],
        protocol=protocol,
        shortest_feasible_path_m=4.0,
        collision=run_standoff["world"].scene.collision,
    )
    assert ev_standoff["evaluation_summary"]["deadlock_fp_effective"] == 1
    assert ev_standoff["wait_and_deadlock"]["deadlock_type"] == "mutual_standoff_deadlock"
    assert ev_standoff["mission_outcome"] == "POLICY_DEADLOCK_FAILURE"

    # (c) Oscillation -> oscillation_deadlock: robot paces back and forth +/-0.35 m/s with zero net goal progress!
    osc_cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "experiments.terminate_on_deadlock=true",
            "scenarios.robot.initial_pose=[-2.0,0.0,0.0]",
            "scenarios.robot.goal=[2.0,0.0]",
            "scenarios.humans.0.initial_pose=[3.5,0.5,-3.14159265]",
        ],
    )
    run_osc = _run_native_schedule(
        osc_cfg,
        seed=91019,
        command_fn=lambda tick, truth: (
            Twist2D(0.35 if (tick // 10) % 2 == 0 else -0.35, 0.0, 0.0),
            False,
        ),
        max_steps=260,
    )
    assert run_osc["end_reason"] == "deadlock_freezing"
    assert run_osc["terminated"] is True
    ev_osc = evaluate_p5_episode(
        run_osc["rows"],
        run_osc["events"],
        timing=run_osc["timing"],
        end_reason=run_osc["end_reason"],
        infra_valid=True,
        goals=run_osc["goals"],
        radii=run_osc["radii"],
        protocol=protocol,
        shortest_feasible_path_m=4.0,
        collision=run_osc["world"].scene.collision,
    )
    assert ev_osc["evaluation_summary"]["deadlock_fp_effective"] == 1
    assert ev_osc["wait_and_deadlock"]["oscillation_s"] > 3.0
    assert ev_osc["wait_and_deadlock"]["deadlock_type"] == "oscillation_deadlock"
    assert ev_osc["mission_outcome"] == "POLICY_DEADLOCK_FAILURE"

    # (d) Standing still 16.0 s (> 12 s old cap) while conflicting human at 5.5 m (> 4 m old cap) moves through corridor:
    # NEVER classified as deadlock!
    long_wait_rows = [
        {
            "time_ns": i * 50_000_000,
            "robot": {"xy": (0.0, 0.0), "yaw": 0.0, "velocity": (0.0, 0.0)},
            "humans": {
                "human_01": {
                    "xy": (5.5 - i * 0.01, 0.0),
                    "yaw": pi,
                    "velocity": (-0.20, 0.0),
                }
            },
            "clearance": {
                "robot_wall_m": 1.0,
                "robot_human_m": 4.5,
                "human_wall_m": 1.0,
                "human_human_m": None,
            },
            "intentional_wait": True,
        }
        for i in range(321)  # 16.0 s
    ]
    lw_analysis = analyze_wait_and_deadlock(
        long_wait_rows, robot_goal_xy=(6.0, 0.0), dt_s=0.05, config=protocol
    )
    assert lw_analysis["standing_still_sufficient_for_deadlock"] is False
    assert lw_analysis["fp_effective_deadlock"] == 0
    assert lw_analysis["is_deadlock"] is False
    assert lw_analysis["intentional_wait_s"] == pytest.approx(16.0)

    _write_evidence(
        "t06_true_deadlock",
        {
            "test": "T06",
            "status": "PASS",
            "stagnation_deadlock": {
                "end_reason": run_stuck["end_reason"],
                "terminated_at_tick": run_stuck["last_valid_tick"],
                "stagnation_s": ev_stuck["wait_and_deadlock"]["stagnation_s"],
                "deadlock_type": ev_stuck["wait_and_deadlock"]["deadlock_type"],
                "gt_is_deadlock": gt_tick["gt_interaction_events"]["is_deadlock"],
                "data_validity_status": ev_stuck["data_validity_status"],
            },
            "mutual_standoff_deadlock": {
                "end_reason": run_standoff["end_reason"],
                "terminated_at_tick": run_standoff["last_valid_tick"],
                "deadlock_type": ev_standoff["wait_and_deadlock"]["deadlock_type"],
            },
            "oscillation_deadlock": {
                "end_reason": run_osc["end_reason"],
                "terminated_at_tick": run_osc["last_valid_tick"],
                "oscillation_s": ev_osc["wait_and_deadlock"]["oscillation_s"],
                "deadlock_type": ev_osc["wait_and_deadlock"]["deadlock_type"],
            },
            "long_16s_active_clearing_not_deadlock": {
                "intentional_wait_s": lw_analysis["intentional_wait_s"],
                "fp_effective_deadlock": lw_analysis["fp_effective_deadlock"],
                "standing_still_sufficient_for_deadlock": lw_analysis[
                    "standing_still_sufficient_for_deadlock"
                ],
            },
        },
    )


def test_t07_infeasible_scene_classification_independent_of_outcome() -> None:
    """T07: Scene infeasibility classification from P1 stays strictly independent of mission outcome & QA."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)
    inf_case = _load_catalog_case("nd_doorway_centerline_counterexample_w090")
    assert inf_case["feasibility"]["classification"] == "INFEASIBLE_UNDER_DECLARED_CONSTRAINTS"

    # Run 1: Short time budget with gentle motion -> TIMEOUT outcome, VALID dataset record.
    cfg_to = OmegaConf.create(inf_case["base_runtime_config"])
    cfg_to.humans = OmegaConf.create(inf_case["backend_configs"]["orca"])
    cfg_to.experiments.duration_ns = 1_500_000_000
    cfg_to.experiments.goal_tolerance_m = 0.30
    cfg_to.experiments.goal_strict_inequality = True
    cfg_to.experiments.terminate_on_deadlock = False
    run_to = _run_native_schedule(
        cfg_to,
        seed=91010,
        command_fn=lambda tick, truth: (Twist2D(0.12, 0.0, 0.0), False),
        human_backend_id="orca",
        max_steps=50,
    )
    ev_to = evaluate_p5_episode(
        run_to["rows"],
        run_to["events"],
        timing=run_to["timing"],
        end_reason=run_to["end_reason"],
        infra_valid=True,
        goals=run_to["goals"],
        radii=run_to["radii"],
        protocol=protocol,
        shortest_feasible_path_m=float(inf_case["shortest_feasible_path_m"]),
        scene_feasibility_status=inf_case["feasibility"]["classification"],
    )

    # Run 2: Aggressive centerline push -> robot_contact SAFETY_FAILURE, still VALID dataset record.
    cfg_col = OmegaConf.create(inf_case["base_runtime_config"])
    cfg_col.humans = OmegaConf.create(inf_case["backend_configs"]["orca"])
    cfg_col.experiments.duration_ns = 10_000_000_000
    cfg_col.experiments.goal_tolerance_m = 0.30
    cfg_col.experiments.goal_strict_inequality = True
    run_col = _run_native_schedule(
        cfg_col,
        seed=91010,
        command_fn=lambda tick, truth: (Twist2D(0.60, 0.0, 0.0), False),
        human_backend_id=None,  # stationary human on centerline forces clean collision
        max_steps=200,
    )
    ev_col = evaluate_p5_episode(
        run_col["rows"],
        run_col["events"],
        timing=run_col["timing"],
        end_reason=run_col["end_reason"],
        infra_valid=True,
        goals=run_col["goals"],
        radii=run_col["radii"],
        protocol=protocol,
        shortest_feasible_path_m=float(inf_case["shortest_feasible_path_m"]),
        scene_feasibility_status=inf_case["feasibility"]["classification"],
    )

    assert ev_to["scene_feasibility_status"] == "INFEASIBLE_UNDER_DECLARED_CONSTRAINTS"
    assert ev_col["scene_feasibility_status"] == "INFEASIBLE_UNDER_DECLARED_CONSTRAINTS"
    assert ev_to["mission_outcome"] == "POLICY_TIMEOUT_FAILURE"
    assert ev_col["mission_outcome"] == "POLICY_SAFETY_FAILURE"
    assert ev_to["data_validity_status"] == "VALID_KEEP_FOR_DATASET"
    assert ev_col["data_validity_status"] == "VALID_KEEP_FOR_DATASET"

    _write_evidence(
        "t07_infeasible_classification_independence",
        {
            "test": "T07",
            "status": "PASS",
            "case_id": inf_case["case_id"],
            "timeout_run": {
                "scene_feasibility_status": ev_to["scene_feasibility_status"],
                "mission_outcome": ev_to["mission_outcome"],
                "data_validity_status": ev_to["data_validity_status"],
            },
            "collision_run": {
                "scene_feasibility_status": ev_col["scene_feasibility_status"],
                "mission_outcome": ev_col["mission_outcome"],
                "data_validity_status": ev_col["data_validity_status"],
            },
        },
    )


def test_t08_spl_and_plr_exact_on_known_shortest_path() -> None:
    """T08: Verify SPL=1.0 & PLR=1.0 on exact known path from 09.01 geometry, detour degradation & null handling."""
    pytest.importorskip("shapely")
    from narrow_nav.dataset.geometry import centre_space, shortest_path
    from narrow_nav.humans.jupedsim_bridge.geometry import build_walkable

    protocol = load_p5_protocol_config(P5_CFG_PATH)
    cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "worlds.width_m=2.0",
            "scenarios.robot.initial_pose=[-2.0,0.0,0.0]",
            "scenarios.robot.goal=[1.0,0.0]",
            "scenarios.humans.0.initial_pose=[4.0,0.5,-3.14159265]",
        ],
    )
    world = build_world(cfg)
    walkable = build_walkable(inspect_world(world).planar_world())
    c_space = centre_space(walkable.polygon, float(world.scene.robot.radius_m))
    ref_route = shortest_path(c_space, (-2.0, 0.0), (1.0, 0.0))
    assert ref_route is not None
    l_ref = float(sum(dist(a, b) for a, b in pairwise(ref_route)))
    assert l_ref == pytest.approx(3.0, abs=1e-4)

    # 1. Exact golden path (PL == L_ref == 3.0 m) -> SPL == 1.0, PLR == 1.0.
    golden_rows = [
        {
            "time_ns": i * 50_000_000,
            "robot": {"xy": (-2.0 + i * 0.05, 0.0), "yaw": 0.0, "velocity": (1.0, 0.0)},
            "humans": {},
            "clearance": {
                "robot_wall_m": 0.82,
                "robot_human_m": None,
                "human_wall_m": None,
                "human_human_m": None,
            },
            "intentional_wait": False,
        }
        for i in range(61)
    ]
    ev_golden = evaluate_p5_episode(
        golden_rows,
        [],
        timing={"robot_control_dt_ns": 50_000_000, "physics_dt_ns": 2_000_000},
        end_reason="goal_reached",
        infra_valid=True,
        goals={"robot": (1.0, 0.0)},
        radii={"robot": 0.18},
        protocol=protocol,
        shortest_feasible_path_m=l_ref,
    )
    assert ev_golden["evaluation_summary"]["spl"] == pytest.approx(1.0, abs=1e-9)
    assert ev_golden["evaluation_summary"]["plr"] == pytest.approx(1.0, abs=1e-9)

    # 2. Native MuJoCo straight path (goal_tolerance_m=0.05 so robot travels nearly full 3.0 m)
    cfg_tight = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "worlds.width_m=2.0",
            "experiments.goal_tolerance_m=0.05",
            "scenarios.robot.initial_pose=[-2.0,0.0,0.0]",
            "scenarios.robot.goal=[1.0,0.0]",
            "scenarios.humans.0.initial_pose=[4.0,0.5,-3.14159265]",
        ],
    )
    run_straight = _run_native_schedule(
        cfg_tight,
        seed=91011,
        command_fn=lambda tick, truth: (Twist2D(0.50, 0.0, 0.0), False),
        max_steps=200,
    )
    assert run_straight["end_reason"] == "goal_reached"
    ev_straight = evaluate_p5_episode(
        run_straight["rows"],
        run_straight["events"],
        timing=run_straight["timing"],
        end_reason=run_straight["end_reason"],
        infra_valid=True,
        goals=run_straight["goals"],
        radii=run_straight["radii"],
        protocol=protocol,
        shortest_feasible_path_m=l_ref,
    )
    assert ev_straight["evaluation_summary"]["spl"] == pytest.approx(1.0, abs=0.01)

    # 3. Native MuJoCo deliberate lateral detour -> PL > L_ref, SPL < 0.95, PLR > 1.05.
    def _detour_cmd(tick: int, truth: Any) -> tuple[Twist2D, bool]:
        rx, ry = truth.robot.pose.x, truth.robot.pose.y
        if rx < -0.5:
            target = (-0.5, 0.70)
        else:
            target = (1.0, 0.0)
        dx, dy = target[0] - rx, target[1] - ry
        d = hypot(dx, dy)
        return Twist2D(0.45 * dx / d, 0.45 * dy / d, 0.0), False

    run_detour = _run_native_schedule(
        cfg_tight,
        seed=91012,
        command_fn=_detour_cmd,
        max_steps=250,
    )
    assert run_detour["end_reason"] == "goal_reached"
    ev_detour = evaluate_p5_episode(
        run_detour["rows"],
        run_detour["events"],
        timing=run_detour["timing"],
        end_reason=run_detour["end_reason"],
        infra_valid=True,
        goals=run_detour["goals"],
        radii=run_detour["radii"],
        protocol=protocol,
        shortest_feasible_path_m=l_ref,
    )
    assert ev_detour["evaluation_summary"]["path_length_m"] > l_ref + 0.15
    assert ev_detour["evaluation_summary"]["spl"] < 0.95
    assert ev_detour["evaluation_summary"]["plr"] > 1.05

    # 4. Missing shortest_feasible_path_m -> explicit None (never silently substituted by Euclidean!).
    ev_missing_ref = evaluate_p5_episode(
        golden_rows,
        [],
        timing={"robot_control_dt_ns": 50_000_000, "physics_dt_ns": 2_000_000},
        end_reason="goal_reached",
        infra_valid=True,
        goals={"robot": (1.0, 0.0)},
        radii={"robot": 0.18},
        protocol=protocol,
        shortest_feasible_path_m=None,
    )
    assert ev_missing_ref["evaluation_summary"]["spl"] is None
    assert ev_missing_ref["quality_metrics"]["spl"]["status"] == "missing_shortest_feasible_path"
    assert ev_missing_ref["evaluation_summary"]["plr"] is None

    # 5. Failed episode -> SPL = 0.0, PLR = None (not_applicable_on_failure).
    ev_fail = evaluate_p5_episode(
        golden_rows[:20],
        [],
        timing={"robot_control_dt_ns": 50_000_000, "physics_dt_ns": 2_000_000},
        end_reason="time_budget",
        infra_valid=True,
        goals={"robot": (1.0, 0.0)},
        radii={"robot": 0.18},
        protocol=protocol,
        shortest_feasible_path_m=l_ref,
    )
    assert ev_fail["evaluation_summary"]["spl"] == 0.0
    assert ev_fail["evaluation_summary"]["plr"] is None
    assert ev_fail["quality_metrics"]["plr"]["status"] == "not_applicable_on_failure"

    _write_evidence(
        "t08_spl_plr_known_path",
        {
            "test": "T08",
            "status": "PASS",
            "shortest_feasible_path_m": l_ref,
            "golden_spl": ev_golden["evaluation_summary"]["spl"],
            "golden_plr": ev_golden["evaluation_summary"]["plr"],
            "native_straight_pl_m": round(ev_straight["evaluation_summary"]["path_length_m"], 4),
            "native_straight_spl": round(ev_straight["evaluation_summary"]["spl"], 4),
            "native_detour_pl_m": round(ev_detour["evaluation_summary"]["path_length_m"], 4),
            "native_detour_spl": round(ev_detour["evaluation_summary"]["spl"], 4),
            "native_detour_plr": round(ev_detour["evaluation_summary"]["plr"], 4),
            "missing_ref_status": ev_missing_ref["quality_metrics"]["spl"]["status"],
            "failed_plr_status": ev_fail["quality_metrics"]["plr"]["status"],
        },
    )


def test_t09_ttc_explicit_status_no_predicted_contact_and_finite() -> None:
    """T09: Verify explicit TTC statuses (no_predicted_contact, finite, no_humans_in_scene) with 0 contacts."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)

    # (a) Parallel non-intersecting offset tracks (y=-0.5 vs y=+0.5, separation 1.0 m > r_sum=0.43 m) -> no contact predicted.
    div_cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "worlds.width_m=2.0",
            "scenarios.robot.initial_pose=[-2.0,-0.5,0.0]",
            "scenarios.robot.goal=[2.0,-0.5]",
            "scenarios.humans.0.initial_pose=[2.0,0.5,-3.14159265]",
            "scenarios.humans.0.goal=[-2.0,0.5]",
        ],
    )
    run_div = _run_native_schedule(
        div_cfg,
        seed=91013,
        command_fn=lambda tick, truth: (Twist2D(0.40, 0.0, 0.0), False),
        max_steps=40,
    )
    assert len(run_div["events"]) == 0
    ev_div = evaluate_p5_episode(
        run_div["rows"],
        run_div["events"],
        timing=run_div["timing"],
        end_reason=run_div["end_reason"],
        infra_valid=True,
        goals=run_div["goals"],
        radii=run_div["radii"],
        protocol=protocol,
    )
    assert ev_div["evaluation_summary"]["min_ttc_s"] is None
    assert ev_div["evaluation_summary"]["ttc_status"] == "no_predicted_contact"
    assert ev_div["quality_metrics"]["social"]["ttc"]["evaluated_pairs"] == 40
    assert ev_div["quality_metrics"]["social"]["ttc"]["finite_pair_count"] == 0

    # (b) Head-on closing trajectory stopped safely before contact -> finite TTC > 0 and near-miss detected.
    close_cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "worlds.width_m=2.0",
            "scenarios.robot.initial_pose=[-2.0,0.0,0.0]",
            "scenarios.robot.goal=[2.0,0.0]",
            "scenarios.humans.0.initial_pose=[-1.0,0.0,-3.14159265]",
        ],
    )
    run_close = _run_native_schedule(
        close_cfg,
        seed=91014,
        command_fn=lambda tick, truth: (
            (Twist2D(0.45, 0.0, 0.0), False) if tick < 15 else (Twist2D(0.0, 0.0, 0.0), True)
        ),
        max_steps=25,
    )
    assert len(run_close["events"]) == 0
    ev_close = evaluate_p5_episode(
        run_close["rows"],
        run_close["events"],
        timing=run_close["timing"],
        end_reason=run_close["end_reason"],
        infra_valid=True,
        goals=run_close["goals"],
        radii=run_close["radii"],
        protocol=protocol,
    )
    assert ev_close["evaluation_summary"]["ttc_status"] == "finite"
    assert 0.0 < ev_close["evaluation_summary"]["min_ttc_s"] < 3.0
    assert len(ev_close["interaction_events"]["near_miss_events"]) >= 1

    # (c) Scene with 0 humans -> explicit no_humans_in_scene status.
    empty_rows = [
        {**r, "humans": {}} for r in run_div["rows"][:10]
    ]
    ev_empty = evaluate_p5_episode(
        empty_rows,
        [],
        timing=run_div["timing"],
        end_reason=None,
        infra_valid=True,
        goals={"robot": (2.0, -0.5)},
        radii={"robot": 0.18},
        protocol=protocol,
    )
    assert ev_empty["evaluation_summary"]["ttc_status"] == "no_humans_in_scene"
    assert ev_empty["evaluation_summary"]["min_ttc_s"] is None
    assert ev_empty["quality_metrics"]["social"]["dh_min"]["status"] == "no_humans_in_scene"

    _write_evidence(
        "t09_ttc_explicit_status",
        {
            "test": "T09",
            "status": "PASS",
            "parallel_no_contact": ev_div["quality_metrics"]["social"]["ttc"],
            "approaching_no_contact": {
                "ttc": ev_close["quality_metrics"]["social"]["ttc"],
                "near_miss_count": len(ev_close["interaction_events"]["near_miss_events"]),
            },
            "no_humans_scene": ev_empty["quality_metrics"]["social"]["ttc"],
        },
    )


def test_t10_crash_physics_anomaly_sensor_invalid_and_qa_status_separation() -> None:
    """T10: Separate valid task failures from infra crash, physics anomaly, sensor invalid & schema errors."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)
    cfg = _compose_p5_config(
        world="corridor",
        scenario="head_on",
        humans="scripted",
        extra_overrides=[
            "worlds.width_m=2.0",
            "scenarios.robot.initial_pose=[-2.0,0.0,0.0]",
            "scenarios.robot.goal=[2.0,0.0]",
            "scenarios.humans.0.initial_pose=[3.0,0.4,-3.14159265]",
        ],
    )

    # 1. Native MuJoCo physics crash (inject NaN into qvel at tick 4 -> SimulationError).
    engine = SimulationLifecycle(MuJoCoAdapter())
    rows: list[dict[str, Any]] = []
    crash_msg = None
    try:
        engine.load(cfg)
        engine.reset(seed=91015)
        truth = engine.get_ground_truth()
        rows.append(_trace_row(truth, engine.get_clearance()))
        for tick in range(3):
            res = engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(0.35, 0.0, 0.0), truth.stamp.timestamp)
            )
            truth = res.ground_truth
            rows.append(_trace_row(truth, res.clearance))
        # Corrupt native physics state to trigger a real runtime crash on tick 4.
        engine._adapter._data.qvel[0] = float("nan")
        with pytest.raises(SimulationError):
            engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(0.35, 0.0, 0.0), truth.stamp.timestamp)
            )
        meta = engine.get_metadata()
        crash_msg = meta.failure
    finally:
        engine.close()

    assert meta.status == "failed"
    assert meta.end_reason == "step_failed"
    assert meta.last_valid_tick == 3
    assert meta.failure_tick == 4

    timing = {"robot_control_dt_ns": 50_000_000, "physics_dt_ns": 2_000_000}
    goals = {"robot": (2.0, 0.0), "human_01": (-3.0, 0.2)}
    radii = {"robot": 0.18, "human_01": 0.25}

    ev_crash = evaluate_p5_episode(
        rows,
        [],
        timing=timing,
        end_reason=meta.end_reason,
        infra_valid=False,
        goals=goals,
        radii=radii,
        protocol=protocol,
        shortest_feasible_path_m=4.0,
        last_valid_tick=meta.last_valid_tick,
        failure_detail=crash_msg,
    )
    assert ev_crash["data_validity_status"] == "QUARANTINE_INFRA_CRASH"
    assert ev_crash["mission_outcome"] == "NOT_EVALUABLE_RUNTIME_FAILED"
    assert ev_crash["evaluation_summary"]["result"] == "INVALID_INFRA"
    assert ev_crash["evaluation_summary"]["success"] is None
    assert ev_crash["valid_window_eligibility"]["eligible_for_production_dataset"] is False
    assert ev_crash["valid_window_eligibility"]["valid_prefix_ticks"] == 3
    assert ev_crash["valid_window_eligibility"]["post_terminal_states_fabricated"] is False

    # 2. Sensor invalid (required sensors corrupted/missing) -> QUARANTINE_SENSOR_INVALID.
    ev_sensor = evaluate_p5_episode(
        rows,
        [],
        timing=timing,
        end_reason="time_budget",
        infra_valid=True,
        sensor_valid=False,
        goals=goals,
        radii=radii,
        protocol=protocol,
        shortest_feasible_path_m=4.0,
    )
    assert ev_sensor["data_validity_status"] == "QUARANTINE_SENSOR_INVALID"
    assert ev_sensor["mission_outcome"] == "NOT_EVALUABLE_SENSOR_INVALID"
    assert ev_sensor["evaluation_summary"]["result"] == "INVALID_SENSOR"
    assert ev_sensor["valid_window_eligibility"]["eligible_for_production_dataset"] is False

    # 3. Physics anomaly (human overlapping wall: human_wall_m = -0.05 m) -> QUARANTINE_PHYSICS_ANOMALY.
    bad_phys_rows = [dict(r) for r in rows]
    bad_phys_rows[-1] = {
        **bad_phys_rows[-1],
        "clearance": {**bad_phys_rows[-1]["clearance"], "human_wall_m": -0.05},
    }
    ev_phys = evaluate_p5_episode(
        bad_phys_rows,
        [],
        timing=timing,
        end_reason="time_budget",
        infra_valid=True,
        goals=goals,
        radii=radii,
        protocol=protocol,
        shortest_feasible_path_m=4.0,
    )
    assert ev_phys["data_validity_status"] == "QUARANTINE_PHYSICS_ANOMALY"
    assert ev_phys["contacts"]["human_physics_valid"] is False
    assert ev_phys["valid_window_eligibility"]["eligible_for_production_dataset"] is False

    # 4. Schema / provenance mismatch -> QUARANTINE_SCHEMA_OR_PROVENANCE_ERROR.
    ev_schema = evaluate_p5_episode(
        rows,
        [],
        timing=timing,
        end_reason="time_budget",
        infra_valid=True,
        schema_provenance_valid=False,
        goals=goals,
        radii=radii,
        protocol=protocol,
        shortest_feasible_path_m=4.0,
    )
    assert ev_schema["data_validity_status"] == "QUARANTINE_SCHEMA_OR_PROVENANCE_ERROR"
    assert ev_schema["valid_window_eligibility"]["eligible_for_production_dataset"] is False

    # 5. Valid policy timeout (normal physics/sensors/schema) -> VALID_KEEP_FOR_DATASET!
    ev_valid_fail = evaluate_p5_episode(
        rows,
        [],
        timing=timing,
        end_reason="time_budget",
        infra_valid=True,
        goals=goals,
        radii=radii,
        protocol=protocol,
        shortest_feasible_path_m=4.0,
    )
    assert ev_valid_fail["data_validity_status"] == "VALID_KEEP_FOR_DATASET"
    assert ev_valid_fail["mission_outcome"] == "POLICY_TIMEOUT_FAILURE"
    assert ev_valid_fail["valid_window_eligibility"]["eligible_for_production_dataset"] is True

    _write_evidence(
        "t10_crash_qa_status_separation",
        {
            "test": "T10",
            "status": "PASS",
            "truth_table": {
                "infra_crash": {
                    "data_validity": ev_crash["data_validity_status"],
                    "mission_outcome": ev_crash["mission_outcome"],
                    "eligible": ev_crash["valid_window_eligibility"][
                        "eligible_for_production_dataset"
                    ],
                    "valid_prefix_ticks": ev_crash["valid_window_eligibility"][
                        "valid_prefix_ticks"
                    ],
                },
                "sensor_invalid": {
                    "data_validity": ev_sensor["data_validity_status"],
                    "mission_outcome": ev_sensor["mission_outcome"],
                    "eligible": ev_sensor["valid_window_eligibility"][
                        "eligible_for_production_dataset"
                    ],
                },
                "physics_anomaly": {
                    "data_validity": ev_phys["data_validity_status"],
                    "human_physics_valid": ev_phys["contacts"]["human_physics_valid"],
                    "eligible": ev_phys["valid_window_eligibility"][
                        "eligible_for_production_dataset"
                    ],
                },
                "schema_provenance_error": {
                    "data_validity": ev_schema["data_validity_status"],
                    "eligible": ev_schema["valid_window_eligibility"][
                        "eligible_for_production_dataset"
                    ],
                },
                "valid_policy_timeout": {
                    "data_validity": ev_valid_fail["data_validity_status"],
                    "mission_outcome": ev_valid_fail["mission_outcome"],
                    "eligible": ev_valid_fail["valid_window_eligibility"][
                        "eligible_for_production_dataset"
                    ],
                },
            },
        },
    )


def test_t11_mppi_closed_loop_p5_evaluation_integration() -> None:
    """Integration fixture (09.07 + 09.10): Closed-loop MPPI + ORCA evaluated under P5 with 0 GT leakage."""
    pytest.importorskip("shapely")
    from narrow_nav.dataset.geometry import centre_space, shortest_path
    from narrow_nav.humans.jupedsim_bridge.geometry import build_walkable
    from narrow_nav.navigation import MPPIBaselineController, load_mppi_baseline_config

    protocol = load_p5_protocol_config(P5_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(CONFIG_DIR / "navigation" / "mppi_baseline_v1.yaml")
    with initialize_config_dir(version_base=None, config_dir=str(CONFIG_DIR)):
        cfg = compose(
            config_name="config",
            overrides=[
                "worlds=corridor",
                "scenarios=head_on",
                "humans=orca",
                "robots=mecanum_robot",
                "sensors=full_p22",
                "sensors.depth=null",
                "simulation.observation_sensors=[lidar,imu,wheel_encoder,odometry]",
                "simulation.human_visuals=proxy",
                "experiments=p5_dataset",
                "experiments.duration_ns=20000000000",
            ],
        )
    world = build_world(cfg)
    walkable = build_walkable(inspect_world(world).planar_world())
    c_space = centre_space(walkable.polygon, float(world.scene.robot.radius_m))
    ref_pts = shortest_path(
        c_space,
        (world.scene.robot.pose.x, world.scene.robot.pose.y),
        (world.scene.robot.goal.x, world.scene.robot.goal.y),
    )
    assert ref_pts is not None
    l_ref = float(sum(dist(a, b) for a, b in pairwise(ref_pts)))

    bundle = build_mecanum_calibration(
        depth_config=world.depth_camera,
        lidar_config=world.lidar,
        imu_config=world.imu,
        wheel_encoder_config=world.wheel_encoder,
        odometry_config=world.odometry,
        lidar_height_m=float(cfg.robots.lidar_height_m),
        depth_camera_height_m=float(cfg.robots.depth_camera_height_m),
    )
    sync = CausalSensorSynchronizer(
        [
            SensorSyncSpec("lidar", max_age_ns=250_000_000, required=True),
            SensorSyncSpec("imu", max_age_ns=100_000_000, required=True),
            SensorSyncSpec("wheel_encoder", max_age_ns=100_000_000, required=True),
            SensorSyncSpec("odometry", max_age_ns=100_000_000, required=True),
        ]
    )
    tracker = SensorHumanTracker(
        bundle, TrackerConfig(enabled=True, use_depth_fusion=False, min_confirm_hits=2)
    )
    reader = PolicyObservationReader(
        episode_id="t11_mppi_p5",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        synchronizer=sync,
        calibration=bundle,
        tracker=tracker,
    )
    ctrl = MPPIBaselineController(mppi_cfg, bundle)
    ctrl.reset(
        episode_id="t11_mppi_p5",
        mission_initial_pose_world=world.scene.robot.pose,
        mission_goal_world_xy=(world.scene.robot.goal.x, world.scene.robot.goal.y),
        seed=191011,
        static_collision=world.scene.collision,
    )
    engine = SimulationLifecycle(
        MuJoCoAdapter(human_motion_enabled=True),
        human_backend=create_human_backend("orca"),
    )
    rows: list[dict[str, Any]] = []
    events: list[dict[str, Any]] = []
    past_actions: list[ActionSubtick] = []
    try:
        engine.load(cfg)
        obs = engine.reset(seed=91011)
        sync.ingest_observation(obs)
        truth = engine.get_ground_truth()
        rows.append(_trace_row(truth, engine.get_clearance()))
        for tick in range(400):
            t_ns = obs.stamp.timestamp.time_ns
            view = reader.build_view(t_ns, tick=tick, past_actions=past_actions)
            assert_policy_view_clean(view)
            plan = ctrl.plan(view)
            res = engine.step(plan.to_robot_action("robot", tick))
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
            truth = res.ground_truth
            rows.append(
                _trace_row(
                    truth,
                    res.clearance,
                    intentional_wait=plan.safety_override,
                    safety_override_reason=plan.safety_override_reason,
                )
            )
            for ev in res.contacts:
                events.append(asdict(ev))
            if res.terminated or res.truncated:
                break
        meta = engine.get_metadata()
    finally:
        engine.close()

    ev = evaluate_p5_episode(
        rows,
        events,
        timing={"robot_control_dt_ns": 50_000_000, "physics_dt_ns": 2_000_000},
        end_reason=meta.end_reason,
        infra_valid=meta.status in ("terminated", "truncated"),
        goals={
            "robot": (world.scene.robot.goal.x, world.scene.robot.goal.y),
            **{h.entity_id: (h.goal.x, h.goal.y) for h in world.scene.humans},
        },
        radii={
            "robot": float(world.scene.robot.radius_m),
            **{
                h.entity_id: float(cfg.scenarios.human_profile.radius_m)
                for h in world.scene.humans
            },
        },
        protocol=protocol,
        shortest_feasible_path_m=l_ref,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
    )
    assert ev["evaluation_summary"]["success"] == 1
    assert ev["evaluation_summary"]["collisions"] == 0
    assert ev["evaluation_summary"]["deadlock_fp_effective"] == 0
    assert ev["evaluation_summary"]["spl"] >= 0.85
    assert ev["mission_outcome"] == "TASK_SUCCESS"
    assert ev["data_validity_status"] == "VALID_KEEP_FOR_DATASET"

    _write_evidence(
        "t11_mppi_closed_loop_p5_integration",
        {
            "test": "T11_MPPI_P5_INTEGRATION",
            "status": "PASS",
            "end_reason": meta.end_reason,
            "ticks": meta.last_valid_tick,
            "shortest_feasible_path_m": round(l_ref, 4),
            "evaluation_summary": ev["evaluation_summary"],
            "mission_outcome": ev["mission_outcome"],
            "data_validity_status": ev["data_validity_status"],
        },
    )
