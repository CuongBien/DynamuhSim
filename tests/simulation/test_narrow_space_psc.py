"""Verification suite for narrow-space PSC metrics (Kirby 2010 + Vega et al. 2018, 2019).

Verifies:
1. Exact 2D ray-vs-wall/obstacle distances on ``WorldCollision`` (axis-aligned boxes,
   rotated rectangles, circular obstacles) and exact parity with native ``mujoco.mj_ray``.
2. Kirby (2010) open-space asymmetric Gaussian (front : side : rear = 1 : 2/3 : 1/2),
   velocity elongation ``(1 + k_v * v_h)``, and SE(2) rotation invariance.
3. Vega et al. (2018, 2019) wall-adaptive lateral contraction bounded below by
   ``sigma_min = (r_R + r_H + d_intimate) / k_sigma``: wall-hugging pass complies with
   ``PSC_adapt`` while head-on charging or violating ``d_intimate`` is penalized.
4. ``PSC_active`` exempting a stopped/yielding robot (``v_R <= v_stop``), ``PII_sec``
   exposure integral, and ``Passing_Speed_mps`` at closest surface approach.
5. Zero-human handling (JSON ``allow_nan=False`` safe) and NumPy array vs dict API parity.
6. End-to-end native MuJoCo corridor integration through ``evaluate_p5_episode``.
"""

from __future__ import annotations

import json
from dataclasses import asdict
from math import cos, exp, hypot, log, pi, sin, sqrt
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest
from hydra import compose, initialize_config_dir

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.geometry import body_velocity_to_world
from narrow_nav.core.types import Twist2D
from narrow_nav.evaluation import (
    NarrowSpacePSCConfig,
    NarrowSpacePSCEvaluator,
    compute_kirby_vega_intrusion,
    evaluate_p5_episode,
    load_p5_protocol_config,
)
from narrow_nav.simulation.lifecycle import SimulationLifecycle
from narrow_nav.simulation.mujoco.adapter import MuJoCoAdapter
from narrow_nav.simulation.world_builder import build_world
from narrow_nav.simulation.world_geometry import (
    Circle,
    Rectangle,
    RotatedRectangle,
    WorldCollision,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO_ROOT / "configs"
P5_CFG_PATH = CONFIG_DIR / "evaluation" / "p5_protocol_v1.yaml"


def test_world_collision_ray_distance_and_mujoco_parity() -> None:
    """Analytical 2D WorldCollision.ray_distance matches geometry and native mujoco.mj_ray."""
    # 1. Analytical check on Rectangle, RotatedRectangle, and Circle.
    floor = Rectangle(-5.0, 5.0, -5.0, 5.0)
    north_wall = Rectangle(-5.0, 5.0, 0.70, 0.90)
    pillar = Circle(2.0, 0.0, 0.30)
    rot_box = RotatedRectangle(Rectangle(-0.5, 0.5, -0.2, 0.2), x=0.0, y=-2.0, yaw=pi / 4.0)
    wc = WorldCollision(
        floors=(floor,),
        walls=(north_wall, pillar, rot_box),
        wall_ids=("north_wall", "static_pillar", "rot_box"),
    )
    assert wc.ray_distance((0.0, 0.20), (0.0, 1.0), max_range_m=5.0) == pytest.approx(0.50, abs=1e-9)
    assert wc.ray_distance((0.0, 0.0), (1.0, 0.0), max_range_m=5.0) == pytest.approx(1.70, abs=1e-9)
    assert wc.ray_distance((0.0, 0.0), (-1.0, 0.0), max_range_m=5.0) == pytest.approx(5.0, abs=1e-9)
    # Ray along -Y hits the rotated 1.0x0.4 box at y=-2.0 rotated 45 deg:
    # nearest corner/edge along x=0 is at y = -2.0 + 0.2*sqrt(2) -> distance = 2.0 - 0.2*sqrt(2).
    assert wc.ray_distance((0.0, 0.0), (0.0, -1.0), max_range_m=5.0) == pytest.approx(
        2.0 - 0.2 * sqrt(2.0), abs=1e-9
    )

    # 2. Exact parity with native MuJoCo mj_ray on a compiled narrow corridor (width=1.40 m).
    with initialize_config_dir(version_base=None, config_dir=str(CONFIG_DIR)):
        cfg = compose(
            config_name="config",
            overrides=[
                "worlds=corridor",
                "worlds.width_m=1.40",
                "scenarios=head_on",
                "humans=scripted",
                "robots=mecanum_robot",
                "experiments=p5_dataset",
                "simulation.human_visuals=proxy",
                "simulation.observation_sensors=[]",
            ],
        )
    world = build_world(cfg)
    model = mujoco.MjSpec.from_string(world.mjcf, assets=dict(world.visual_assets)).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    origin = (0.0, 0.25)
    for angle in (-pi / 2.0, -pi / 4.0, pi / 2.0, pi / 3.0):
        dx, dy = cos(angle), sin(angle)
        d_analytical = world.scene.collision.ray_distance(origin, (dx, dy), max_range_m=5.0)
        geomid = np.zeros(1, dtype=np.int32)
        geomgroup = np.array([1, 1, 0, 0, 0, 0], dtype=np.uint8)
        d_mj = float(
            mujoco.mj_ray(
                model,
                data,
                np.array([origin[0], origin[1], 0.5], dtype=np.float64),
                np.array([dx, dy, 0.0], dtype=np.float64),
                geomgroup,
                1,
                -1,
                geomid,
            )
        )
        d_mj_clamped = d_mj if (0.0 <= d_mj <= 5.0) else 5.0
        assert d_analytical == pytest.approx(d_mj_clamped, abs=1e-6)


def test_kirby_2010_open_space_asymmetry_and_velocity_elongation() -> None:
    """In open space, Kirby+Vega reduces exactly to Kirby (2010) 1 : 2/3 : 1/2 with (1 + k_v*v_h)."""
    cfg = NarrowSpacePSCConfig(
        sigma_0_m=0.80,
        k_vel_s_per_m=0.50,
        tau_ps=0.50,
        d_intimate_m=0.25,
        open_space_wall_clearance_m=5.0,
    )
    v_h = 1.0  # sigma_front = 1.2, sigma_side = 0.8, sigma_rear = 0.6 (> sigma_min=0.5775)
    d = 1.0

    front = compute_kirby_vega_intrusion(
        (d, 0.0),
        (0.0, 0.0),
        (v_h, 0.0),
        human_heading_rad=0.0,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        wall_clearance_m=5.0,
        config=cfg,
    )
    side = compute_kirby_vega_intrusion(
        (0.0, d),
        (0.0, 0.0),
        (v_h, 0.0),
        human_heading_rad=0.0,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        wall_clearance_m=5.0,
        config=cfg,
    )
    rear = compute_kirby_vega_intrusion(
        (-d, 0.0),
        (0.0, 0.0),
        (v_h, 0.0),
        human_heading_rad=0.0,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        wall_clearance_m=5.0,
        config=cfg,
    )

    assert front["gamma"] == pytest.approx(1.0)
    assert front["sigma_front_adj_m"] == pytest.approx(1.20)
    assert side["sigma_side_adj_m"] == pytest.approx(0.80)
    assert rear["sigma_rear_nom_m"] == pytest.approx(0.60)
    assert front["intrusion"] == pytest.approx(exp(-(d**2) / (2.0 * 1.20**2)), abs=1e-12)
    assert side["intrusion"] == pytest.approx(exp(-(d**2) / (2.0 * 0.80**2)), abs=1e-12)
    assert rear["intrusion"] == pytest.approx(exp(-(d**2) / (2.0 * 0.60**2)), abs=1e-12)
    assert front["intrusion"] > side["intrusion"] > rear["intrusion"]

    # Velocity elongation strictly increases frontal intrusion at the same distance.
    front_slow = compute_kirby_vega_intrusion(
        (d, 0.0),
        (0.0, 0.0),
        (0.2, 0.0),
        human_heading_rad=0.0,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        wall_clearance_m=5.0,
        config=cfg,
    )
    assert front["intrusion"] > front_slow["intrusion"]

    # SE(2) rotation invariance: rotating human heading & relative vector by theta preserves I.
    theta = 0.73
    rot_front = compute_kirby_vega_intrusion(
        (d * cos(theta), d * sin(theta)),
        (0.0, 0.0),
        (v_h * cos(theta), v_h * sin(theta)),
        human_heading_rad=theta,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        wall_clearance_m=5.0,
        config=cfg,
    )
    assert rot_front["intrusion"] == pytest.approx(front["intrusion"], abs=1e-12)


def test_vega_wall_adaptive_contraction_and_intimate_floor() -> None:
    """In a 1.50 m corridor, Vega contraction allows wall-hugging pass while enforcing d_intimate floor."""
    cfg = NarrowSpacePSCConfig()
    # Corridor y in [-0.75, +0.75] (width = 1.50 m):
    corridor = WorldCollision(
        floors=(Rectangle(-10.0, 10.0, -0.75, 0.75),),
        walls=(
            Rectangle(-10.0, 10.0, -0.95, -0.75),
            Rectangle(-10.0, 10.0, 0.75, 0.95),
        ),
        wall_ids=("south_wall", "north_wall"),
    )
    # Human walking along +X near north wall (y=+0.38, v_h=1.0 m/s):
    # Robot hugging south wall (y=-0.47, d_center=0.85 m < 1.20 m classic Hall radius,
    # d_surf = 0.85 - 0.43 = 0.42 m >= 0.25 m intimate margin).
    # Ray from human (0, 0.38) toward robot (0, -0.47) hits south wall at d_wall = 1.13 m.
    # d_avail = 1.13 - 0.43 = 0.70 m -> d_avail / k_sigma = 0.5945 m < sigma_side_nom (0.80 m).
    ev = NarrowSpacePSCEvaluator(
        collision=corridor,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        dt_s=0.10,
        config=cfg,
    )
    tick = ev.step(
        (0.0, -0.47),
        (0.30, 0.0),
        {"human_01": {"xy": (0.0, 0.38), "yaw": 0.0, "velocity": (1.0, 0.0)}},
    )
    assert tick["min_wall_clearance_m"] == pytest.approx(1.13, abs=1e-6)
    assert tick["intimate_ok"] is True
    assert tick["psc_adapt_ok"] is True  # Wall-hugging pass complies with Vega adapted zone!
    assert tick["psc_classic_ok"] is False  # Classic 1.2 m Hall zone falsely flags violation!

    # Compare against open space at the exact same robot-human offset:
    # In open space (d_wall=5.0 m), sigma_side_nom=0.80 m -> I = exp(-0.85^2/(2*0.8^2)) = 0.569 > 0.50 -> violation!
    open_res = compute_kirby_vega_intrusion(
        (0.0, -0.47),
        (0.0, 0.38),
        (1.0, 0.0),
        human_heading_rad=0.0,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        wall_clearance_m=5.0,
        config=cfg,
    )
    assert open_res["intrusion"] > cfg.tau_ps

    # Intimate space hard floor: squeezing to d_surf = 0.15 m (< d_intimate=0.25 m) MUST violate BOTH ISC and PSC_adapt!
    ev_tight = NarrowSpacePSCEvaluator(
        collision=corridor,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        dt_s=0.10,
        config=cfg,
    )
    # d_center = 0.43 + 0.15 = 0.58 m -> y_r = 0.38 - 0.58 = -0.20 m
    tight = ev_tight.step(
        (0.0, -0.20),
        (0.30, 0.0),
        {"human_01": {"xy": (0.0, 0.38), "yaw": 0.0, "velocity": (1.0, 0.0)}},
    )
    assert tight["min_surf_dist_m"] == pytest.approx(0.15, abs=1e-6)
    assert tight["intimate_ok"] is False
    assert tight["psc_adapt_ok"] is False

    # Charging straight head-on (x' = +0.75 m, y' = 0) along corridor axis (d_wall large):
    # MUST still violate PSC_adapt!
    head_on = ev_tight.step(
        (0.75, 0.38),
        (-0.35, 0.0),
        {"human_01": {"xy": (0.0, 0.38), "yaw": 0.0, "velocity": (1.0, 0.0)}},
    )
    assert head_on["psc_adapt_ok"] is False


def test_psc_active_pii_and_passing_speed() -> None:
    """PSC_active exempts stopped yielding, PII captures exposure duration, Passing_Speed captures v_R(t*)."""
    cfg = NarrowSpacePSCConfig(v_stop_mps=0.05)

    # 1. Stopped yielding robot (v_r = 0.02 <= 0.05 m/s) while human walks right past inside tau_ps.
    ev_yield = NarrowSpacePSCEvaluator(dt_s=0.10, config=cfg)
    for _ in range(10):
        ev_yield.step(
            (0.60, 0.0),
            (0.02, 0.0),
            {"human_01": {"xy": (0.0, 0.0), "yaw": 0.0, "velocity": (0.8, 0.0)}},
        )
    s_yield = ev_yield.summarize()
    assert s_yield["PSC_adapt"] == pytest.approx(0.0)
    assert s_yield["PSC_active"] == pytest.approx(1.0)  # Yielding robot is NOT penalized!

    # 2. Moving intruder at exact same relative geometry (v_r = 0.40 > 0.05 m/s).
    ev_move = NarrowSpacePSCEvaluator(dt_s=0.10, config=cfg)
    for _ in range(10):
        ev_move.step(
            (0.60, 0.0),
            (0.40, 0.0),
            {"human_01": {"xy": (0.0, 0.0), "yaw": 0.0, "velocity": (0.8, 0.0)}},
        )
    s_move = ev_move.summarize()
    assert s_move["PSC_adapt"] == pytest.approx(0.0)
    assert s_move["PSC_active"] == pytest.approx(0.0)

    # 3. PII exposure duration: 5 ticks (0.5 s) vs 50 ticks (5.0 s) at identical intrusion -> exact 10x ratio.
    ev_brief = NarrowSpacePSCEvaluator(dt_s=0.10, config=cfg)
    ev_linger = NarrowSpacePSCEvaluator(dt_s=0.10, config=cfg)
    for _ in range(5):
        ev_brief.step((0.70, 0.0), (0.30, 0.0), [(0.0, 0.0)], [(0.5, 0.0)])
    for _ in range(50):
        ev_linger.step((0.70, 0.0), (0.30, 0.0), [(0.0, 0.0)], [(0.5, 0.0)])
    assert ev_linger.summarize()["PII_sec"] == pytest.approx(
        10.0 * ev_brief.summarize()["PII_sec"], rel=1e-9
    )

    # 4. Passing_Speed_mps equals robot speed specifically at t* = argmin_t d_surf(t).
    ev_pass = NarrowSpacePSCEvaluator(robot_radius_m=0.18, human_radius_m=0.25, dt_s=0.10, config=cfg)
    trajectory = [
        ((2.0, 0.0), (0.50, 0.0)),   # far, fast
        ((1.2, 0.0), (0.35, 0.0)),   # approaching, slowing
        ((0.73, 0.0), (0.14, 0.0)),  # closest approach: d_surf = 0.30 m, speed = 0.14 m/s!
        ((1.5, 0.0), (0.45, 0.0)),   # receding, accelerating
    ]
    for r_xy, r_v in trajectory:
        ev_pass.step(r_xy, r_v, [(0.0, 0.0)], [(0.0, 0.0)])
    s_pass = ev_pass.summarize()
    assert s_pass["closest_tick_index"] == 2
    assert s_pass["Min_Surf_Dist_m"] == pytest.approx(0.30, abs=1e-9)
    assert s_pass["Passing_Speed_mps"] == pytest.approx(0.14, abs=1e-9)


def test_narrow_space_psc_zero_human_and_array_api_json_safe() -> None:
    """Zero-human episodes stay JSON-safe with explicit None; array and dict APIs match identically."""
    ev_zero = NarrowSpacePSCEvaluator(dt_s=0.05)
    for _ in range(5):
        ev_zero.step((0.0, 0.0), (0.25, 0.0), {})
    summary_zero = ev_zero.summarize()
    assert summary_zero["status"] == "no_humans_in_scene"
    for key in (
        "ISC",
        "PSC_adapt",
        "PSC_active",
        "PSC_classic_1.2m",
        "PII_sec",
        "Min_Surf_Dist_m",
        "Passing_Speed_mps",
    ):
        assert summary_zero[key] is None
    json.dumps(summary_zero, allow_nan=False)

    # Dict API vs NumPy array API parity.
    ev_dict = NarrowSpacePSCEvaluator(robot_radius_m=0.18, human_radius_m=0.25, dt_s=0.05)
    ev_arr = NarrowSpacePSCEvaluator(robot_radius_m=0.18, human_radius_m=0.25, dt_s=0.05)
    h_pos = np.array([[1.0, 0.3], [-0.5, -0.4]], dtype=np.float64)
    h_vel = np.array([[-0.6, 0.0], [0.4, 0.1]], dtype=np.float64)
    ev_dict.step(
        (0.1, -0.1),
        (0.25, 0.05),
        {
            "h0": {"xy": (1.0, 0.3), "yaw": pi, "velocity": (-0.6, 0.0)},
            "h1": {"xy": (-0.5, -0.4), "yaw": 0.0, "velocity": (0.4, 0.1)},
        },
    )
    ev_arr.step(np.array([0.1, -0.1]), np.array([0.25, 0.05]), h_pos, h_vel)
    sd, sa = ev_dict.summarize(), ev_arr.summarize()
    for key in (
        "ISC",
        "PSC_adapt",
        "PSC_active",
        "PSC_classic_1.2m",
        "PII_sec",
        "Min_Surf_Dist_m",
        "Passing_Speed_mps",
    ):
        assert sd[key] == pytest.approx(sa[key], abs=1e-12)


def test_native_mujoco_p5_narrow_corridor_integration() -> None:
    """Full MuJoCo native corridor episode evaluated via evaluate_p5_episode populates narrow-space PSC."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)
    assert protocol.narrow_space_psc.sigma_0_m == pytest.approx(0.80)
    assert protocol.narrow_space_psc.k_vel_s_per_m == pytest.approx(0.50)
    assert protocol.narrow_space_psc.tau_ps == pytest.approx(0.50)
    assert protocol.narrow_space_psc.k_sigma == pytest.approx(sqrt(-2.0 * log(0.50)), abs=1e-9)
    assert protocol.narrow_space_psc.d_intimate_m == pytest.approx(0.25)
    assert protocol.narrow_space_psc.r_classic_m == pytest.approx(1.20)
    assert protocol.narrow_space_psc.v_stop_mps == pytest.approx(0.05)

    with initialize_config_dir(version_base=None, config_dir=str(CONFIG_DIR)):
        cfg = compose(
            config_name="config",
            overrides=[
                "worlds=corridor",
                "worlds.width_m=1.40",
                "scenarios=head_on",
                "humans=scripted",
                "robots=mecanum_robot",
                "experiments=p5_dataset",
                "simulation.human_visuals=proxy",
                "simulation.observation_sensors=[]",
                "scenarios.robot.initial_pose=[-1.2,-0.38,0.0]",
                "scenarios.robot.goal=[1.2,-0.38]",
                "scenarios.humans.0.initial_pose=[0.0,0.35,-3.14159265]",
                "scenarios.humans.0.goal=[-3.0,0.35]",
            ],
        )

    world = build_world(cfg)
    engine = SimulationLifecycle(MuJoCoAdapter(human_motion_enabled=False))
    rows: list[dict[str, Any]] = []
    events: list[dict[str, Any]] = []
    try:
        engine.load(cfg)
        engine.reset(seed=91099)
        truth = engine.get_ground_truth()
        rv_w = body_velocity_to_world(truth.robot.velocity, truth.robot.pose)
        rows.append(
            {
                "time_ns": truth.stamp.timestamp.time_ns,
                "robot": {
                    "xy": (truth.robot.pose.x, truth.robot.pose.y),
                    "yaw": truth.robot.pose.yaw,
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
                "clearance": asdict(engine.get_clearance()),
                "intentional_wait": False,
            }
        )
        for _ in range(260):
            # Slow down smoothly when passing alongside human near x=0.
            vx = 0.18 if abs(truth.robot.pose.x) < 0.5 else 0.45
            res = engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(vx, 0.0, 0.0), truth.stamp.timestamp)
            )
            truth = res.ground_truth
            rv_w = body_velocity_to_world(truth.robot.velocity, truth.robot.pose)
            rows.append(
                {
                    "time_ns": truth.stamp.timestamp.time_ns,
                    "robot": {
                        "xy": (truth.robot.pose.x, truth.robot.pose.y),
                        "yaw": truth.robot.pose.yaw,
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
                    "clearance": asdict(res.clearance),
                    "intentional_wait": False,
                }
            )
            for c_ev in res.contacts:
                events.append(asdict(c_ev))
            if res.terminated or res.truncated:
                break
        meta = engine.get_metadata()
    finally:
        engine.close()

    assert meta.end_reason == "goal_reached"
    assert len(events) == 0

    ev = evaluate_p5_episode(
        rows,
        events,
        timing={"robot_control_dt_ns": 50_000_000, "physics_dt_ns": 2_000_000},
        end_reason=meta.end_reason,
        infra_valid=True,
        goals={
            "robot": (world.scene.robot.goal.x, world.scene.robot.goal.y),
            "human_01": (world.scene.humans[0].goal.x, world.scene.humans[0].goal.y),
        },
        radii={"robot": float(world.scene.robot.radius_m), "human_01": 0.25},
        protocol=protocol,
        shortest_feasible_path_m=2.40,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
        collision=world.scene.collision,
    )
    ns = ev["quality_metrics"]["social"]["narrow_space_psc"]
    s = ev["evaluation_summary"]

    assert ns["status"] == "evaluated"
    assert ns["wall_clearance_source"] == "world_collision_raycast_2d"
    assert ns["is_pass_fail_gate"] is False
    assert ns["denominator_ticks"] == len(rows) - 1
    assert ns["ISC"] == pytest.approx(1.0)  # d_surf ~ 0.30 m >= 0.25 m throughout!
    assert 0.0 <= ns["PSC_classic_1.2m"] < 1.0
    assert ns["PSC_adapt"] >= ns["PSC_classic_1.2m"]
    assert ns["PSC_active"] >= ns["PSC_adapt"]
    assert ns["PII_sec"] > 0.0
    assert ns["Min_Surf_Dist_m"] == pytest.approx(0.30, abs=0.05)
    assert 0.10 <= ns["Passing_Speed_mps"] <= 0.30
    assert hypot(0.0, ns["Passing_Speed_mps"]) == pytest.approx(s["passing_speed_mps"])

    # Flat summary fields match nested narrow_space_psc block identically.
    assert s["intimate_space_compliance_isc"] == ns["ISC"]
    assert s["psc_adapt"] == ns["PSC_adapt"]
    assert s["psc_active"] == ns["PSC_active"]
    assert s["psc_classic_1_2m"] == ns["PSC_classic_1.2m"]
    assert s["pii_s"] == ns["PII_sec"]
    assert s["min_surf_dist_m"] == ns["Min_Surf_Dist_m"]
    assert s["passing_speed_mps"] == ns["Passing_Speed_mps"]
    assert s["success"] == 1
    assert ev["mission_outcome"] == "TASK_SUCCESS"
    assert ev["data_validity_status"] == "VALID_KEEP_FOR_DATASET"

    # Full payload must be strictly JSON-serializable without NaN/Inf.
    json.dumps(ev, allow_nan=False)
