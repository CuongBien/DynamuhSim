"""D15b verification suite: Standardized PSC (non-circular Mecanum) & DH_min (TASK 09.10).

Verifies every requirement of Researcher Decision D15b:
1. Verified physical Mecanum footprint polygon from compiled MuJoCo MJCF (chassis + 4 wheels
   with 48 rollers across all rotation phases + LiDAR + D435i camera mast/housing; NOT chassis-only
   and NOT defaulting to r=0.18 m circle).
2. Exact Euclidean distance from human center to rotated robot polygon footprint at front edge,
   side edge, corner, interior, arbitrary robot headings, and multi-human scenes.
3. Exact PSC threshold boundary (< 0.45 m violates, == 0.45 m complies, > 0.45 m complies),
   range [0, 1], higher is better, 20 Hz evaluation cadence, denominator ticks, and raw distance logs.
4. Mathematical equivalence to SocNavGym circular PSC when footprint is circular.
5. Official DH_min = minimum center-to-center Euclidean distance (SocNavGym + Francis et al.
   ACM THRI 2025, Table I), with physical collider clearance kept separately in
   ``min_human_edge_clearance_m`` without sharing the 0.45 m PSC threshold.
6. Zero-human episode handling (explicit ``None`` + ``no_humans_in_scene``).
7. Narrow-environment native MuJoCo proof (Francis et al. Principle P8 & Guideline M3):
   fixed 0.45 m threshold, low PSC (< 0.98) does NOT fail, terminate, or quarantine a valid
   collision-free episode, and preserves stratified ``scenario_context``.
"""

from __future__ import annotations

import json
from dataclasses import asdict
from math import cos, hypot, pi, sin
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
    DEFAULT_MECANUM_FOOTPRINT_XY_M,
    DEFAULT_MECANUM_GOAL_TOLERANCE_M,
    P5_SCHEMA_VERSION,
    compute_footprint_circumscribed_diameter_m,
    evaluate_p5_episode,
    load_p5_protocol_config,
    point_to_convex_polygon_distance_m,
    regular_polygon_circle_approximation,
    socnavgym_circular_psc_compliant,
    validate_convex_footprint_polygon,
)
from narrow_nav.simulation.lifecycle import SimulationLifecycle
from narrow_nav.simulation.mujoco.adapter import MuJoCoAdapter
from narrow_nav.simulation.world_builder import build_world

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO_ROOT / "configs"
P5_CFG_PATH = CONFIG_DIR / "evaluation" / "p5_protocol_v1.yaml"
EVIDENCE_DIR = REPO_ROOT / "runs" / "task_09_10_local" / "evidence"


def _write_evidence(name: str, payload: dict[str, Any]) -> Path:
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    path = EVIDENCE_DIR / f"{name}.json"
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return path


def _synthetic_rows(
    specs: list[tuple[tuple[float, float], float, dict[str, tuple[float, float]]]],
    *,
    dt_ns: int = 50_000_000,
) -> list[dict[str, Any]]:
    """Build synthetic GT rows: first entry is reset (tick 0), subsequent entries are post-reset."""
    rows: list[dict[str, Any]] = []
    for idx, (r_xy, r_yaw, humans_map) in enumerate(specs):
        rows.append(
            {
                "time_ns": idx * dt_ns,
                "robot": {"xy": r_xy, "yaw": r_yaw, "velocity": (0.20, 0.0)},
                "humans": {
                    hid: {"xy": h_xy, "yaw": pi, "velocity": (0.0, 0.0)}
                    for hid, h_xy in humans_map.items()
                },
                "clearance": {
                    "robot_wall_m": 1.0,
                    "robot_human_m": 0.5,
                    "human_wall_m": 1.0,
                    "human_human_m": None,
                },
                "intentional_wait": False,
            }
        )
    return rows


def test_d15b_01_mecanum_footprint_verified_against_compiled_mujoco_across_wheel_phases() -> None:
    """Verify configured polygon footprint encloses 100% of Mecanum geoms across all wheel phases."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)
    assert P5_SCHEMA_VERSION == 4
    assert protocol.psc_threshold_m == pytest.approx(0.45)
    assert protocol.psc_compliance_comparison == "ge"
    assert protocol.psc_is_pass_fail_gate is False
    assert protocol.robot_footprint_polygon_xy_m == DEFAULT_MECANUM_FOOTPRINT_XY_M
    assert protocol.goal_tolerance_m == pytest.approx(
        compute_footprint_circumscribed_diameter_m(DEFAULT_MECANUM_FOOTPRINT_XY_M), abs=1e-6
    )
    assert protocol.goal_tolerance_m == pytest.approx(DEFAULT_MECANUM_GOAL_TOLERANCE_M, abs=1e-6)

    with initialize_config_dir(version_base=None, config_dir=str(CONFIG_DIR)):
        cfg = compose(
            config_name="config",
            overrides=[
                "worlds=corridor",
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
    rid = model.body("robot").id
    wheel_jids = [
        model.joint(f"robot/{w}_axle").qposadr[0]
        for w in ("front_left", "front_right", "rear_left", "rear_right")
    ]

    max_x = max_y = 0.0
    chassis_half_x = chassis_half_y = 0.0
    for deg in range(0, 30, 3):
        mujoco.mj_resetData(model, data)
        for adr in wheel_jids:
            data.qpos[adr] = np.radians(deg)
        mujoco.mj_forward(model, data)
        rp = data.xpos[rid]
        rm = data.xmat[rid].reshape(3, 3)
        for gid in range(model.ngeom):
            if not (model.geom_contype[gid] or model.geom_conaffinity[gid]):
                continue
            cur = int(model.geom_bodyid[gid])
            while cur and cur != rid:
                cur = int(model.body_parentid[cur])
            if cur != rid:
                continue
            loc_c = rm.T @ (data.geom_xpos[gid] - rp)
            loc_ax = rm.T @ data.geom_xmat[gid].reshape(3, 3)
            sz = model.geom_size[gid]
            gt = model.geom_type[gid]
            if gt == mujoco.mjtGeom.mjGEOM_BOX:
                ex = abs(loc_ax[0, 0]) * sz[0] + abs(loc_ax[0, 1]) * sz[1] + abs(loc_ax[0, 2]) * sz[2]
                ey = abs(loc_ax[1, 0]) * sz[0] + abs(loc_ax[1, 1]) * sz[1] + abs(loc_ax[1, 2]) * sz[2]
                if model.geom(gid).name.endswith("chassis_collision"):
                    chassis_half_x, chassis_half_y = float(sz[0]), float(sz[1])
            elif gt == mujoco.mjtGeom.mjGEOM_CAPSULE:
                ex = float(sz[0]) + abs(loc_ax[0, 2]) * float(sz[1])
                ey = float(sz[0]) + abs(loc_ax[1, 2]) * float(sz[1])
            elif gt == mujoco.mjtGeom.mjGEOM_CYLINDER:
                ex = float(np.hypot(loc_ax[0, 0], loc_ax[0, 1]) * sz[0] + abs(loc_ax[0, 2]) * sz[1])
                ey = float(np.hypot(loc_ax[1, 0], loc_ax[1, 1]) * sz[0] + abs(loc_ax[1, 2]) * sz[1])
            else:
                ex = ey = float(sz[0])
            max_x = max(max_x, abs(float(loc_c[0])) + ex)
            max_y = max(max_y, abs(float(loc_c[1])) + ey)

    poly = protocol.robot_footprint_polygon_xy_m
    poly_hx = max(abs(x) for x, _ in poly)
    poly_hy = max(abs(y) for _, y in poly)
    # 1. Encloses 100% of swept physical robot geoms (including protruding mecanum wheels/rollers).
    assert poly_hx >= max_x - 1e-12
    assert poly_hy >= max_y - 1e-12
    # 2. Tight envelope (within 0.1 mm of true swept physical boundary — NOT 0.18 m guard circle!).
    assert poly_hx - max_x < 1e-4
    assert poly_hy - max_y < 1e-4
    # 3. Strictly accounts for protruding mecanum wheels beyond chassis_collision (y=0.1135 > 0.1000).
    assert poly_hy > chassis_half_y + 0.013
    assert poly_hx > chassis_half_x + 0.0005
    assert max(hypot(x, y) for x, y in poly) < 0.18  # Not defaulting to r=0.18 m circle!

    _write_evidence(
        "d15b_01_mecanum_physical_footprint",
        {
            "test": "D15b-01",
            "status": "PASS",
            "source_mjcf": "sim/mujoco/models/robots/mecanum_robot/robot.xml",
            "chassis_half_xy_m": [chassis_half_x, chassis_half_y],
            "swept_wheels_rollers_max_xy_m": [round(max_x, 6), round(max_y, 6)],
            "configured_footprint_polygon_xy_m": [[x, y] for x, y in poly],
            "configured_half_xy_m": [poly_hx, poly_hy],
            "wheel_lateral_protrusion_beyond_chassis_m": round(poly_hy - chassis_half_y, 6),
            "roller_longitudinal_protrusion_beyond_chassis_m": round(max_x - chassis_half_x, 6),
            "corner_radius_m": round(hypot(poly_hx, poly_hy), 6),
        },
    )


def test_d15b_02_polygon_distance_front_side_corner_headings_and_boundaries() -> None:
    """Verify front/side/corner/interior distances, rotation invariance & exact 0.45 m boundary."""
    poly = validate_convex_footprint_polygon(DEFAULT_MECANUM_FOOTPRINT_XY_M)
    hx, hy = 0.12082, 0.11350

    # 1. Front edge (+X), rear edge (-X), left side (+Y), right side (-Y), corner, and interior.
    assert point_to_convex_polygon_distance_m(
        (hx + 0.45, 0.0), poly, robot_xy=(0.0, 0.0), robot_yaw_rad=0.0
    ) == pytest.approx(0.45, abs=1e-12)
    assert point_to_convex_polygon_distance_m(
        (-(hx + 0.45), 0.05), poly, robot_xy=(0.0, 0.0), robot_yaw_rad=0.0
    ) == pytest.approx(0.45, abs=1e-12)
    assert point_to_convex_polygon_distance_m(
        (0.0, hy + 0.45), poly, robot_xy=(0.0, 0.0), robot_yaw_rad=0.0
    ) == pytest.approx(0.45, abs=1e-12)
    assert point_to_convex_polygon_distance_m(
        (-0.05, -(hy + 0.45)), poly, robot_xy=(0.0, 0.0), robot_yaw_rad=0.0
    ) == pytest.approx(0.45, abs=1e-12)

    # Corner at 45 deg outside (+hx, +hy): Euclidean distance to corner vertex == 0.45 m!
    off = 0.45 / (2.0**0.5)
    assert point_to_convex_polygon_distance_m(
        (hx + off, hy + off), poly, robot_xy=(0.0, 0.0), robot_yaw_rad=0.0
    ) == pytest.approx(0.45, abs=1e-12)

    # Interior & boundary points -> 0.0 m.
    assert point_to_convex_polygon_distance_m(
        (0.05, -0.05), poly, robot_xy=(0.0, 0.0), robot_yaw_rad=0.0
    ) == 0.0
    assert point_to_convex_polygon_distance_m(
        (hx, hy), poly, robot_xy=(0.0, 0.0), robot_yaw_rad=0.0
    ) == 0.0

    # 2. Rigid-body SE(2) invariance across arbitrary robot poses & headings.
    r_xy = (1.75, -0.85)
    local_probes = [
        ("front_exact_045", (hx + 0.45, 0.0), 0.45),
        ("side_exact_045", (0.0, hy + 0.45), 0.45),
        ("corner_exact_045", (hx + off, hy + off), 0.45),
        ("front_below_045", (hx + 0.449, 0.0), 0.449),
        ("side_above_045", (0.0, -(hy + 0.451)), 0.451),
    ]
    for yaw in (0.0, pi / 6.0, pi / 4.0, pi / 2.0, 3.0 * pi / 4.0, -pi / 3.0, pi):
        c, s = cos(yaw), sin(yaw)
        for _label, (lx, ly), expected in local_probes:
            wx = r_xy[0] + c * lx - s * ly
            wy = r_xy[1] + s * lx + c * ly
            got = point_to_convex_polygon_distance_m(
                (wx, wy), poly, robot_xy=r_xy, robot_yaw_rad=yaw
            )
            assert got == pytest.approx(expected, abs=1e-12)

    # 3. Rotating ONLY the robot changes distance (proving yaw-sensitivity of non-circular footprint!).
    # Human at world (+0.57, 0.0):
    # - yaw = 0 deg (front faces human): d = 0.57 - 0.12082 = 0.44918 m (< 0.45 -> VIOLATES!)
    # - yaw = 90 deg (side faces human): d = 0.57 - 0.11350 = 0.45650 m (>= 0.45 -> COMPLIES!)
    d_yaw0 = point_to_convex_polygon_distance_m(
        (0.57, 0.0), poly, robot_xy=(0.0, 0.0), robot_yaw_rad=0.0
    )
    d_yaw90 = point_to_convex_polygon_distance_m(
        (0.57, 0.0), poly, robot_xy=(0.0, 0.0), robot_yaw_rad=pi / 2.0
    )
    assert d_yaw0 == pytest.approx(0.57 - hx, abs=1e-12)
    assert d_yaw90 == pytest.approx(0.57 - hy, abs=1e-12)
    assert d_yaw0 < 0.45 < d_yaw90

    # 4. Full evaluator test with multi-human & exact <0.45 / ==0.45 / >0.45 ticks + rotated yaw!
    protocol = load_p5_protocol_config(P5_CFG_PATH)
    # 5 post-reset ticks:
    #   tick 1: front edge exact == 0.45 m (plus distant h2) -> COMPLIANT
    #   tick 2: rotated yaw=pi/4 corner exact == 0.45 m (plus distant h2) -> COMPLIANT
    #   tick 3: side edge 0.451 m (plus h2 at 0.449 m -> worst-case human violates!) -> VIOLATING
    #   tick 4: front edge 0.449 m -> VIOLATING
    #   tick 5: yaw=pi/2 human at (0.57, 0.0) -> side dist 0.4565 m -> COMPLIANT
    c45, s45 = cos(pi / 4.0), sin(pi / 4.0)
    corner_wx = c45 * (hx + off) - s45 * (hy + off)
    corner_wy = s45 * (hx + off) + c45 * (hy + off)
    rows = _synthetic_rows(
        [
            ((0.0, 0.0), 0.0, {"h1": (2.0, 0.0), "h2": (3.0, 0.0)}),  # reset tick 0
            ((0.0, 0.0), 0.0, {"h1": (hx + 0.45, 0.0), "h2": (2.5, 1.0)}),  # compliant (== 0.45)
            ((0.0, 0.0), pi / 4.0, {"h1": (corner_wx, corner_wy), "h2": (-2.0, 0.0)}),  # compliant (== 0.45 rotated corner)
            ((0.0, 0.0), 0.0, {"h1": (0.0, hy + 0.451), "h2": (-(hx + 0.449), 0.0)}),  # violating (h2 < 0.45)
            ((0.0, 0.0), 0.0, {"h1": (hx + 0.449, 0.0), "h2": (3.0, 0.0)}),  # violating (< 0.45)
            ((0.0, 0.0), pi / 2.0, {"h1": (0.57, 0.0), "h2": (0.0, 2.0)}),  # compliant (rotated side 0.4565)
        ]
    )
    ev = evaluate_p5_episode(
        rows,
        [],
        timing={"robot_control_dt_ns": 50_000_000, "physics_dt_ns": 2_000_000},
        end_reason="goal_reached",
        infra_valid=True,
        goals={"robot": (0.0, 0.0), "h1": (0.0, 0.0), "h2": (0.0, 0.0)},
        radii={"robot": 0.18, "h1": 0.25, "h2": 0.25},
        protocol=protocol,
        shortest_feasible_path_m=1.0,
    )
    psc = ev["quality_metrics"]["social"]["psc"]
    dh = ev["quality_metrics"]["social"]["dh_min"]
    raw = ev["quality_metrics"]["social"]["raw_distances"]

    assert psc["compliant_ticks"] == 3
    assert psc["violating_ticks"] == 2
    assert psc["denominator_ticks"] == 5
    assert psc["evaluation_frequency_hz"] == pytest.approx(20.0)
    assert psc["value"] == pytest.approx(3.0 / 5.0, abs=1e-12)
    assert ev["evaluation_summary"]["personal_space_compliance_psc"] == pytest.approx(0.6)

    # DH_min MUST be center-to-center Euclidean min (tick 3 side h1 at y = hy + 0.451 = 0.5645 m <
    # tick 4 front h1 at x = hx + 0.449 = 0.56982 m — demonstrating how side-facing vs front-facing
    # geometry separates center-to-center DH_min from polygon-footprint PSC!),
    # while min_human_edge_clearance_m is kept separately (0.5645 - 0.43 = 0.1345 m)!
    expected_dh_min = hy + 0.451
    assert dh["value_m"] == pytest.approx(expected_dh_min, abs=1e-12)
    assert ev["evaluation_summary"]["dh_min_m"] == pytest.approx(expected_dh_min, abs=1e-12)
    assert ev["evaluation_summary"]["min_human_center_distance_m"] == pytest.approx(
        expected_dh_min, abs=1e-12
    )
    assert ev["evaluation_summary"]["min_human_edge_clearance_m"] == pytest.approx(
        expected_dh_min - 0.43, abs=1e-12
    )
    assert ev["evaluation_summary"]["min_human_footprint_distance_m"] == pytest.approx(
        0.449, abs=1e-12
    )
    assert len(raw["per_tick_min_footprint_distance_m"]) == 5
    assert len(raw["per_tick_min_center_distance_m"]) == 5
    assert len(raw["per_tick_min_edge_clearance_m"]) == 5

    _write_evidence(
        "d15b_02_polygon_geometry_and_boundaries",
        {
            "test": "D15b-02",
            "status": "PASS",
            "yaw_sensitivity_at_x057": {
                "yaw_0_deg_front_dist_m": round(d_yaw0, 6),
                "yaw_90_deg_side_dist_m": round(d_yaw90, 6),
            },
            "multi_human_boundary_episode": {
                "psc": psc["value"],
                "compliant_ticks": psc["compliant_ticks"],
                "violating_ticks": psc["violating_ticks"],
                "denominator_ticks": psc["denominator_ticks"],
                "dh_min_center_m": round(dh["value_m"], 6),
                "min_edge_clearance_m": round(dh["min_edge_clearance_m"], 6),
                "per_tick_min_footprint_distance_m": [
                    round(v, 6) for v in raw["per_tick_min_footprint_distance_m"]
                ],
            },
        },
    )


def test_d15b_03_circular_footprint_equivalence_with_socnavgym() -> None:
    """Verify adapted polygon PSC is equivalent to SocNavGym circular PSC when footprint is circular."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)
    max_dist_err = 0.0
    checked_points = 0

    for r_robot in (0.18, 0.25, 0.30):
        circle_poly = regular_polygon_circle_approximation(r_robot, num_sides=1024)
        for angle_deg in range(0, 360, 15):
            ang = np.radians(angle_deg)
            for gap in (0.0, 0.20, 0.449, 0.451, 0.80):
                d_center = r_robot + gap
                h_xy = (1.2 + d_center * cos(ang), -0.4 + d_center * sin(ang))
                r_xy = (1.2, -0.4)
                d_poly = point_to_convex_polygon_distance_m(
                    h_xy, circle_poly, robot_xy=r_xy, robot_yaw_rad=0.37
                )
                d_socnav = max(0.0, hypot(h_xy[0] - r_xy[0], h_xy[1] - r_xy[1]) - r_robot)
                max_dist_err = max(max_dist_err, abs(d_poly - d_socnav))
                assert (d_poly >= 0.45 - 1e-12) == socnavgym_circular_psc_compliant(
                    h_xy, r_xy, robot_radius_m=r_robot, threshold_m=0.45
                )
                checked_points += 1

    assert max_dist_err < 2e-6

    # Also verify full episode PSC rate matches SocNavGym circular rate identically!
    r_circ = 0.20
    circle_poly = regular_polygon_circle_approximation(r_circ, num_sides=1024)
    gaps = [0.20, 0.449, 0.451, 0.60, 1.00, 0.44, 0.50, 0.10]
    specs = [((0.0, 0.0), 0.0, {"h1": (2.0, 0.0)})]
    for idx, gap in enumerate(gaps):
        ang = idx * 0.7
        d_c = r_circ + gap
        specs.append(((0.0, 0.0), idx * 0.4, {"h1": (d_c * cos(ang), d_c * sin(ang))}))
    rows = _synthetic_rows(specs)
    ev = evaluate_p5_episode(
        rows,
        [],
        timing={"robot_control_dt_ns": 50_000_000, "physics_dt_ns": 2_000_000},
        end_reason="goal_reached",
        infra_valid=True,
        goals={"robot": (0.0, 0.0), "h1": (0.0, 0.0)},
        radii={"robot": r_circ, "h1": 0.25},
        protocol=protocol,
        robot_footprint_xy_m=circle_poly,
    )
    expected_socnav_psc = sum(
        socnavgym_circular_psc_compliant(
            row["humans"]["h1"]["xy"], row["robot"]["xy"], robot_radius_m=r_circ, threshold_m=0.45
        )
        for row in rows[1:]
    ) / len(rows[1:])
    assert ev["evaluation_summary"]["personal_space_compliance_psc"] == pytest.approx(
        expected_socnav_psc, abs=1e-12
    )

    _write_evidence(
        "d15b_03_socnavgym_circular_equivalence",
        {
            "test": "D15b-03",
            "status": "PASS",
            "checked_points": checked_points,
            "max_polygon_vs_circle_dist_err_m": max_dist_err,
            "episode_polygon_psc": ev["evaluation_summary"]["personal_space_compliance_psc"],
            "episode_socnavgym_circular_psc": expected_socnav_psc,
        },
    )


def test_d15b_04_narrow_corridor_native_low_psc_not_failure_and_zero_human_handling() -> None:
    """Native MuJoCo narrow corridor: low PSC (<0.98) stays SUCCESS & VALID; 0-human returns None."""
    protocol = load_p5_protocol_config(P5_CFG_PATH)

    # Native 0.90 m corridor: robot passes beside a stationary human at y=+0.20 m (robot at y=-0.26 m).
    # Center separation = 0.46 m; robot side footprint at y=-0.26+0.1135 = -0.1465 m ->
    # footprint-to-human-center dist = 0.3465 m (< 0.45 m -> violates PSC during passing!)
    # while physical clearance is safe (0 collisions!) and robot reaches goal cleanly!
    with initialize_config_dir(version_base=None, config_dir=str(CONFIG_DIR)):
        cfg = compose(
            config_name="config",
            overrides=[
                "worlds=corridor",
                "worlds.width_m=0.90",
                "scenarios=head_on",
                "humans=scripted",
                "robots=mecanum_robot",
                "experiments=p5_dataset",
                "simulation.human_visuals=proxy",
                "simulation.observation_sensors=[]",
                "scenarios.robot.initial_pose=[-0.90,-0.26,0.0]",
                "scenarios.robot.goal=[0.60,-0.26]",
                "scenarios.humans.0.initial_pose=[-0.15,0.19,-3.14159265]",
                "scenarios.humans.0.goal=[-3.0,0.19]",
            ],
        )
    world = build_world(cfg)
    engine = SimulationLifecycle(MuJoCoAdapter(human_motion_enabled=False))
    rows: list[dict[str, Any]] = []
    events: list[dict[str, Any]] = []
    try:
        engine.load(cfg)
        engine.reset(seed=91055)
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
        for _ in range(120):
            res = engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(0.45, 0.0, 0.0), truth.stamp.timestamp)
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
        shortest_feasible_path_m=1.50,
        scene_feasibility_status="SPATIALLY_FEASIBLE",
        scenario_context={
            "scenario_card_id": "FA",
            "corridor_width_m": 0.90,
            "people_count": 1,
            "policy_id": "scripted_narrow_pass",
        },
    )
    s = ev["evaluation_summary"]
    psc_block = ev["quality_metrics"]["social"]["psc"]
    dh_block = ev["quality_metrics"]["social"]["dh_min"]

    # Low PSC (< 0.98) in narrow 0.90 m corridor NEVER causes failure or quarantine!
    assert psc_block["threshold_m"] == pytest.approx(0.45)  # Fixed threshold!
    assert psc_block["is_pass_fail_gate"] is False
    assert 0.0 <= s["personal_space_compliance_psc"] < 0.90
    assert s["collisions"] == 0
    assert s["success"] == 1
    assert s["result"] == "PASS"
    assert ev["mission_outcome"] == "TASK_SUCCESS"
    assert ev["data_validity_status"] == "VALID_KEEP_FOR_DATASET"
    assert ev["valid_window_eligibility"]["eligible_for_production_dataset"] is True
    assert ev["scenario_context"]["corridor_width_m"] == pytest.approx(0.90)
    # DH_min is center-to-center (~0.45 m) while physical edge clearance is kept separately (~0.02 m).
    assert s["dh_min_m"] == pytest.approx(dh_block["min_center_distance_m"], abs=1e-12)
    assert s["dh_min_m"] > s["min_human_footprint_distance_m"] > s["min_human_edge_clearance_m"]

    # Zero-human scene: explicit None & no_humans_in_scene (never fabricated 0.0 or 1.0!).
    empty_rows = [{**r, "humans": {}} for r in rows[:10]]
    ev_zero = evaluate_p5_episode(
        empty_rows,
        [],
        timing={"robot_control_dt_ns": 50_000_000, "physics_dt_ns": 2_000_000},
        end_reason=None,
        infra_valid=True,
        goals={"robot": (0.60, -0.25)},
        radii={"robot": 0.18},
        protocol=protocol,
    )
    assert ev_zero["evaluation_summary"]["personal_space_compliance_psc"] is None
    assert ev_zero["evaluation_summary"]["dh_min_m"] is None
    assert ev_zero["evaluation_summary"]["min_human_edge_clearance_m"] is None
    assert ev_zero["quality_metrics"]["social"]["psc"]["status"] == "no_humans_in_scene"
    assert ev_zero["quality_metrics"]["social"]["dh_min"]["status"] == "no_humans_in_scene"

    _write_evidence(
        "d15b_04_narrow_corridor_and_zero_human",
        {
            "test": "D15b-04",
            "status": "PASS",
            "corridor_width_m": 0.90,
            "psc": round(s["personal_space_compliance_psc"], 6),
            "psc_threshold_m": psc_block["threshold_m"],
            "psc_is_pass_fail_gate": psc_block["is_pass_fail_gate"],
            "dh_min_center_m": round(s["dh_min_m"], 6),
            "min_footprint_distance_m": round(s["min_human_footprint_distance_m"], 6),
            "min_edge_clearance_m": round(s["min_human_edge_clearance_m"], 6),
            "collisions": s["collisions"],
            "success": s["success"],
            "mission_outcome": ev["mission_outcome"],
            "data_validity_status": ev["data_validity_status"],
            "zero_human_psc_status": ev_zero["quality_metrics"]["social"]["psc"]["status"],
            "zero_human_dh_min_status": ev_zero["quality_metrics"]["social"]["dh_min"]["status"],
        },
    )
