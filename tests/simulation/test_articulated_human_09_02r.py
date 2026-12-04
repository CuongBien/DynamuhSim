"""TASK 09.02R — Pose-dependent Articulated Human Collision Geometry Comparative Suite.

Compares Baseline A (fixed_cylinder, r=0.25 m, h=1.70 m) against Proposed B
(articulated 13-part multi-collider attached to Quaternius bones) across:
  - T01: Data-driven 13-part collider construction, groups/masks, and exact 3D vertex-to-collider
         geometric approximation error across all idle/walk/run keyframes (male & female).
  - T02: Pose & animation diversity (idle, walk, run, sidestep) A vs B.
  - T03: Shoulder rotation (0, 30, 45, 60, 90 deg) lateral width + active PoseDependentMotionGuard
         narrow-corridor wall-hugging passability proof.
  - T04: Mocap/kinematic contact limit verification (human-wall via mj_geomDistance vs solver)
         and per-body-part physical robot-human solver contacts (data.contact).
  - T05: Same-timestamp Depth / LiDAR / GT BEV synchronization (no collider leakage into Depth,
         LiDAR group 3 hits articulated limbs, pose-dependent GT BEV without altering P1-P5 schema).
  - T06: Corridors (0.90 m, 1.20 m, 2.10 m), narrow doorway (nd_doorway_wait_w090),
         4 native backends (orca, sfm_jupedsim, avm_jupedsim, csm_jupedsim), and wall-clock cost.
"""

from __future__ import annotations

import json
import os
from math import isclose, radians
from pathlib import Path
from time import perf_counter
from typing import Any

import mujoco
import numpy as np
import pytest

from narrow_nav.core.actions import HumanMotion, RobotAction
from narrow_nav.core.protocols import HumanBackendConfig
from narrow_nav.core.states import HumanContext
from narrow_nav.core.types import Twist2D, Velocity2D
from narrow_nav.dataset.ground_truth import extract_gt_tick, load_gt_primitives_config
from narrow_nav.simulation.configuration import compose_config
from narrow_nav.simulation.lifecycle import SimulationLifecycle
from narrow_nav.simulation.mujoco.adapter import MuJoCoAdapter
from narrow_nav.simulation.mujoco.human_geometry_diagnostics import (
    DIAGNOSTIC_YAW_DEGS,
    NATIVE_BACKENDS,
    REPO_ROOT,
    HumanGeometrySession,
    _skin_character,
)
from narrow_nav.visualization.human_animation import forward_kinematics
from narrow_nav.visualization.human_bundle import load_character
from narrow_nav.visualization.human_colliders import (
    ANATOMICAL_SEGMENTS,
    fit_articulated_colliders,
)
from narrow_nav.visualization.human_skin import bind_pose
from tests.native_jupedsim import requires_native_jupedsim

GT_YAML = REPO_ROOT / "configs/dataset/gt_primitives_v1.yaml"


def _emit(name: str, payload: dict[str, Any]) -> None:
    out_dir = os.environ.get("NARROW_NAV_09_02R_EVIDENCE")
    if not out_dir:
        return
    dest = Path(out_dir)
    dest.mkdir(parents=True, exist_ok=True)
    (dest / f"{name}.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )


@pytest.fixture
def egl(monkeypatch):
    module = pytest.importorskip("mujoco.egl", exc_type=ImportError)
    try:
        ctx = module.GLContext(16, 16)
        ctx.make_current()
        ctx.free()
    except (ImportError, RuntimeError) as exc:
        pytest.skip(f"headless MuJoCo EGL context unavailable: {exc}")
    monkeypatch.setattr(mujoco, "GLContext", module.GLContext)
    monkeypatch.setenv("MUJOCO_GL", "egl")


def _signed_dist_points_to_cylinder(
    pts: np.ndarray, radius_m: float = 0.25, height_m: float = 1.70
) -> np.ndarray:
    """Exact 3D signed distance from vertices (N, 3) to upright cylinder centered at (0, 0, h/2)."""
    dr = np.hypot(pts[:, 0], pts[:, 1]) - radius_m
    dz = np.abs(pts[:, 2] - height_m * 0.5) - height_m * 0.5
    outside = np.hypot(np.maximum(dr, 0.0), np.maximum(dz, 0.0))
    inside = np.minimum(np.maximum(dr, dz), 0.0)
    return outside + inside


def _signed_dist_points_to_articulated(
    pts: np.ndarray, primitives: tuple[dict[str, Any], ...]
) -> np.ndarray:
    """Exact 3D signed distance from vertices (N, 3) to the union of articulated boxes/capsules."""
    best = np.full(len(pts), np.inf, dtype=np.float64)
    for prim in primitives:
        pos = np.asarray(prim["pos"], dtype=np.float64)
        mat = np.asarray(prim["mat"], dtype=np.float64)
        size = np.asarray(prim["size"], dtype=np.float64)
        # Transform world vertices into geom local frame
        local = (pts - pos[None, :]) @ mat
        if prim["type"] == "box":
            q = np.abs(local) - size[None, :]
            outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
            inside = np.minimum(np.max(q, axis=1), 0.0)
            sd = outside + inside
        elif prim["type"] == "capsule":
            r, hl = float(size[0]), float(size[1])
            z_clamped = np.clip(local[:, 2], -hl, hl)
            dx = local[:, 0]
            dy = local[:, 1]
            dz = local[:, 2] - z_clamped
            sd = np.sqrt(dx * dx + dy * dy + dz * dz) - r
        else:
            continue
        best = np.minimum(best, sd)
    return best


class _ConstantVelocityHumanBackend:
    """Deterministic scripted backend for controlled motion-guard feasibility tests."""

    backend_id = "scripted"
    backend_version = "scripted_test_09_02r"

    def __init__(self, vx: float, vy: float) -> None:
        self._vx = vx
        self._vy = vy
        self._ids: tuple[str, ...] = ()

    def reset(
        self, config: HumanBackendConfig, seed: int, entity_ids: tuple[str, ...]
    ) -> None:
        self._ids = entity_ids

    def propose(self, context: HumanContext) -> tuple[HumanMotion, ...]:
        return tuple(
            HumanMotion(hid, Velocity2D(self._vx, self._vy), context.stamp.timestamp)
            for hid in self._ids
        )


def test_t01_articulated_collider_specs_and_approximation_error():
    """T01: Verify 13-part data-driven fit, MJCF masks, and massive overhang reduction vs Baseline A."""
    summary: dict[str, Any] = {"characters": {}}
    for cname in ("casual_male", "casual_female"):
        ch = load_character(REPO_ROOT / "sim/mujoco/assets/humans" / cname)
        spec = fit_articulated_colliders(ch)
        assert len(spec.segments) == len(ANATOMICAL_SEGMENTS) == 13
        assert spec.covered_vertices == spec.total_vertices

        # Verify torso anisotropy (shoulder width > chest-back depth)
        torso = next(s for s in spec.segments if s.name == "torso")
        assert torso.geom_type == "box"
        # In Quaternius Torso local frame: X = left-right shoulder width, Z = front-back depth
        assert torso.size_m[0] > torso.size_m[2] * 1.25

        # Build articulated MuJoCo session to verify compiled geoms & compute exact 3D error
        sess = HumanGeometrySession(
            "V01", enable_sensors=False, collider_mode="articulated"
        )
        try:
            if cname != "casual_male":
                sess.set_isolated_character(cname)
            else:
                sess.reset()
            # Legacy cylinder must be demoted to group 4 with contype=0, conaffinity=0
            leg = sess.model.geom("human_01/collision")
            assert int(leg.group[0]) == 4
            assert int(leg.contype[0]) == 0
            assert int(leg.conaffinity[0]) == 0

            # Exactly 13 active articulated colliders in group 3 with contype=8, conaffinity=2
            art_gids = sess.adapter._human_col_geoms["human_01"]
            assert len(art_gids) == 13
            for gid in art_gids:
                assert int(sess.model.geom_group[gid]) == 3
                assert int(sess.model.geom_contype[gid]) == 8
                assert int(sess.model.geom_conaffinity[gid]) == 2

            # Evaluate vertex-to-collider signed distance error across ALL keyframes of idle/walk/run
            bp, bq = bind_pose(ch)
            bq_inv = bq.copy()
            bq_inv[:, 1:] *= -1.0
            clip_errors: dict[str, Any] = {}
            for clip_name in ("idle", "walk", "run"):
                sess.active_animation_name = clip_name
                clip = ch.clips[clip_name]
                a_over_all: list[np.ndarray] = []
                b_over_all: list[np.ndarray] = []
                a_abs_all: list[np.ndarray] = []
                b_abs_all: list[np.ndarray] = []
                for fi in range(len(clip.times)):
                    sess.manual_clip_frame = fi
                    sess.apply_isolated_pose()
                    wp, wq = forward_kinematics(
                        clip.positions[fi],
                        clip.rotations[fi],
                        ch.parents,
                        ch.levels,
                        (0.0, 0.0, 0.0),
                        0.0,
                    )
                    sv, _, _ = _skin_character(
                        ch, wp, wq, bind_pos=bp, bind_quat_inv=bq_inv
                    )
                    prims = sess.adapter.export_human_collider_primitives()
                    sd_a = _signed_dist_points_to_cylinder(sv, 0.25, 1.70)
                    sd_b = _signed_dist_points_to_articulated(sv, prims)
                    a_over_all.append(np.maximum(sd_a, 0.0))
                    b_over_all.append(np.maximum(sd_b, 0.0))
                    a_abs_all.append(np.abs(sd_a))
                    b_abs_all.append(np.abs(sd_b))
                a_ov = np.concatenate(a_over_all)
                b_ov = np.concatenate(b_over_all)
                a_ab = np.concatenate(a_abs_all)
                b_ab = np.concatenate(b_abs_all)
                clip_errors[clip_name] = {
                    "baseline_a_max_overhang_m": float(a_ov.max()),
                    "baseline_a_p95_overhang_m": float(np.percentile(a_ov, 95.0)),
                    "baseline_a_mean_overhang_m": float(a_ov.mean()),
                    "baseline_a_overhang_rmse_m": float(np.sqrt(np.mean(a_ov**2))),
                    "baseline_a_surface_rmse_m": float(np.sqrt(np.mean(a_ab**2))),
                    "proposed_b_max_overhang_m": float(b_ov.max()),
                    "proposed_b_p95_overhang_m": float(np.percentile(b_ov, 95.0)),
                    "proposed_b_mean_overhang_m": float(b_ov.mean()),
                    "proposed_b_overhang_rmse_m": float(np.sqrt(np.mean(b_ov**2))),
                    "proposed_b_surface_rmse_m": float(np.sqrt(np.mean(b_ab**2))),
                }
            # Proposed B must dramatically cut walk & run overhang and signed surface RMSE
            assert clip_errors["walk"]["proposed_b_max_overhang_m"] < 0.08
            assert (
                clip_errors["walk"]["proposed_b_max_overhang_m"]
                < clip_errors["walk"]["baseline_a_max_overhang_m"] * 0.30
            )
            assert (
                clip_errors["walk"]["proposed_b_overhang_rmse_m"]
                < clip_errors["walk"]["baseline_a_overhang_rmse_m"] * 0.25
            )
            assert (
                clip_errors["run"]["proposed_b_max_overhang_m"]
                < clip_errors["run"]["baseline_a_max_overhang_m"] * 0.20
            )
            assert (
                clip_errors["walk"]["proposed_b_surface_rmse_m"]
                < clip_errors["walk"]["baseline_a_surface_rmse_m"] * 0.60
            )
            summary["characters"][cname] = {
                "total_vertices": spec.total_vertices,
                "covered_vertices": spec.covered_vertices,
                "segments": [
                    {
                        "name": s.name,
                        "bone": s.bone_name,
                        "type": s.geom_type,
                        "size_m": list(s.size_m),
                        "vertices": s.vertex_count,
                        "fit_rule": s.fit_rule,
                    }
                    for s in spec.segments
                ],
                "approximation_error": clip_errors,
            }
        finally:
            sess.close()

    _emit("t01_collider_specs_and_error", summary)


def test_t02_pose_and_animation_diversity_a_vs_b():
    """T02: Compare Baseline A vs Proposed B across idle, walk, run, and sidestep."""
    rows: dict[str, Any] = {}
    for mode_key, cmode in (("baseline_a", "fixed_cylinder"), ("proposed_b", "articulated")):
        sess = HumanGeometrySession("V01", enable_sensors=False, collider_mode=cmode)
        try:
            sess.reset()
            mode_out = {}
            for anim in ("idle", "walk", "run", "sidestep"):
                sess.active_animation_name = anim
                if anim == "sidestep":
                    sess.manual_clip_frame = 5
                    sess._isolated_phase_s = 0.60
                    sess.diagnostic_yaw_override_deg = 90.0
                    sess.apply_isolated_pose()
                else:
                    sess.diagnostic_yaw_override_deg = 0.0
                    sess.jump_to_peak_overhang_frame()
                span_x = sess.adapter.measure_human_lateral_widths((1.0, 0.0))["human_01"]
                span_y = sess.adapter.measure_human_lateral_widths((0.0, 1.0))["human_01"]
                mode_out[anim] = {
                    "span_x_m": span_x["width_m"],
                    "span_y_m": span_y["width_m"],
                }
            rows[mode_key] = mode_out
        finally:
            sess.close()

    # Baseline A is strictly invariant (0.500 m along both X and Y across all animations)
    for anim in ("idle", "walk", "run", "sidestep"):
        assert isclose(rows["baseline_a"][anim]["span_x_m"], 0.50, abs_tol=1e-6)
        assert isclose(rows["baseline_a"][anim]["span_y_m"], 0.50, abs_tol=1e-6)

    # Proposed B changes substantially with animation stride and sidestep orientation!
    assert rows["proposed_b"]["run"]["span_x_m"] > rows["proposed_b"]["walk"]["span_x_m"]
    assert rows["proposed_b"]["walk"]["span_x_m"] > rows["proposed_b"]["idle"]["span_x_m"] + 0.45
    assert rows["proposed_b"]["sidestep"]["span_y_m"] > rows["proposed_b"]["idle"]["span_y_m"]
    _emit("t02_pose_animation_diversity", rows)


def test_t03_shoulder_rotation_and_motion_guard_passability():
    """T03: Shoulder rotation (0/30/45/60/90 deg) changes lateral width AND real wall-hugging feasibility."""
    rotation_table: dict[str, list[dict[str, float]]] = {}
    for cname in ("casual_male", "casual_female"):
        sess_a = HumanGeometrySession(
            "V02", enable_sensors=False, collider_mode="fixed_cylinder"
        )
        sess_b = HumanGeometrySession(
            "V02", enable_sensors=False, collider_mode="articulated"
        )
        try:
            for s in (sess_a, sess_b):
                if cname != "casual_male":
                    s.set_isolated_character(cname)
                else:
                    s.reset()
                s.active_animation_name = "idle"
                s.manual_clip_frame = 0
            entries = []
            for deg in DIAGNOSTIC_YAW_DEGS:
                sess_a.diagnostic_yaw_override_deg = deg
                sess_a.apply_isolated_pose()
                sess_b.diagnostic_yaw_override_deg = deg
                sess_b.apply_isolated_pose()
                wa = sess_a.adapter.measure_human_lateral_widths((0.0, 1.0))["human_01"]["width_m"]
                wb = sess_b.adapter.measure_human_lateral_widths((0.0, 1.0))["human_01"]["width_m"]
                entries.append(
                    {
                        "yaw_deg": deg,
                        "baseline_a_lateral_width_m": wa,
                        "proposed_b_lateral_width_m": wb,
                        "delta_width_m": wb - wa,
                    }
                )
            rotation_table[cname] = entries
            # Baseline A invariant at 0.50 m; Proposed B narrows strongly from 0 deg to 90 deg
            assert all(isclose(e["baseline_a_lateral_width_m"], 0.50, abs_tol=1e-6) for e in entries)
            w0 = entries[0]["proposed_b_lateral_width_m"]
            w90 = entries[-1]["proposed_b_lateral_width_m"]
            assert w0 > 0.44
            assert w90 < 0.34
            assert w0 - w90 > 0.14
        finally:
            sess_a.close()
            sess_b.close()

    # Active physics PoseDependentMotionGuard feasibility test in 0.90 m corridor:
    # Command human to step laterally (+Y) toward north wall (y = +0.45 m) under:
    #   (1) Baseline A fixed_cylinder (0 deg & 90 deg)
    #   (2) Proposed B articulated at yaw_offset=0 deg (shoulders perpendicular to corridor)
    #   (3) Proposed B articulated at yaw_offset=90 deg (shoulders turned parallel to wall!)
    def _run_wall_hug(collider_mode: str, yaw_offset_deg: float) -> dict[str, Any]:
        cfg = compose_config(
            REPO_ROOT / "configs",
            overrides=[
                "worlds=corridor",
                "worlds.width_m=0.90",
                "scenarios=head_on",
                "robots=mecanum_robot",
                "experiments=smoke",
                "experiments.terminate_on_contact=false",
                "scenarios.robot.initial_pose=[-3.0,0.0,0.0]",
                "scenarios.robot.goal=[3.0,0.0]",
                "scenarios.humans=[{id:human_01,initial_pose:[0.0,0.0,0.0],goal:[3.0,0.0]}]",
                "simulation.human_visuals=quaternius",
                f"+simulation.human_collider_mode={collider_mode}",
                "simulation.observation_sensors=[]",
            ],
        )
        # Command lateral sidestep toward north wall (+Y) with slow velocity so idle/tight stance is tested
        backend = _ConstantVelocityHumanBackend(0.0, 0.30)
        adapter = MuJoCoAdapter(human_motion_enabled=True)
        # Keep facing +X (0 deg) or turned +90 deg relative to heading:
        # Note: heading_from_velocity sets root yaw = +pi/2 when moving +Y,
        # so to face along corridor (+X, shoulders wide across Y) we offset -90 deg;
        # to turn shoulders parallel to corridor wall (narrow across Y) we keep offset 0 deg (facing +Y)!
        adapter.set_human_pose_controls(
            yaw_offsets_rad={"human_01": radians(yaw_offset_deg)},
            clip_overrides={"human_01": "idle"},
        )
        engine = SimulationLifecycle(adapter, human_backend=backend)
        try:
            engine.load(cfg)
            engine.reset(seed=90210)
            total_blocked = 0
            for _ in range(30):
                truth = engine.get_ground_truth()
                res = engine.step(
                    RobotAction(truth.robot.entity_id, Twist2D(0.0, 0.0, 0.0), truth.stamp.timestamp)
                )
                total_blocked += res.human_motion_blocked_substeps
            final_truth = engine.get_ground_truth()
            hy = final_truth.humans[0].pose.y
            lat = adapter.measure_human_lateral_widths((0.0, 1.0))["human_01"]
            free_gap_for_robot_m = lat["min_m"] - (-0.45)  # gap between human south edge & south wall
            return {
                "final_human_y_m": hy,
                "human_south_edge_y_m": lat["min_m"],
                "human_north_edge_y_m": lat["max_m"],
                "human_lateral_width_m": lat["width_m"],
                "free_corridor_gap_m": free_gap_for_robot_m,
                "blocked_substeps": total_blocked,
                "final_human_wall_clearance_m": engine.get_clearance().human_wall_m,
            }
        finally:
            engine.close()

    # When moving +Y, root heading = +90 deg (+Y):
    # - yaw_offset = -90 deg -> body faces +X (shoulders span Y -> WIDE across corridor)
    # - yaw_offset =   0 deg -> body faces +Y (chest-back spans Y -> NARROW across corridor!)
    hug_a_wide = _run_wall_hug("fixed_cylinder", -90.0)
    hug_a_narrow = _run_wall_hug("fixed_cylinder", 0.0)
    hug_b_wide = _run_wall_hug("articulated", -90.0)
    hug_b_narrow = _run_wall_hug("articulated", 0.0)

    # Under Baseline A, rotating shoulders has ZERO effect on wall-hugging distance or free gap!
    assert isclose(hug_a_wide["final_human_y_m"], hug_a_narrow["final_human_y_m"], abs_tol=1e-6)
    assert isclose(hug_a_narrow["free_corridor_gap_m"], 0.40, abs_tol=0.02)

    # Under Proposed B with PoseDependentMotionGuard, turning shoulders parallel to the wall
    # physically allows the human to step closer to the wall and opens >0.55 m free passing gap!
    assert hug_b_narrow["final_human_y_m"] > hug_b_wide["final_human_y_m"] + 0.06
    assert hug_b_narrow["free_corridor_gap_m"] > hug_a_narrow["free_corridor_gap_m"] + 0.14
    assert hug_b_narrow["free_corridor_gap_m"] > 0.55
    assert hug_b_narrow["final_human_wall_clearance_m"] >= -1e-4

    _emit(
        "t03_shoulder_rotation_and_passability",
        {
            "rotation_table": rotation_table,
            "wall_hug_090m": {
                "baseline_a_shoulders_across_corridor": hug_a_wide,
                "baseline_a_shoulders_turned_90deg": hug_a_narrow,
                "proposed_b_shoulders_across_corridor": hug_b_wide,
                "proposed_b_shoulders_turned_90deg": hug_b_narrow,
            },
        },
    )


def test_t04_mocap_contact_limits_and_per_body_part_robot_contacts():
    """T04: Verify mocap human-wall mj_geomDistance penetration AND real solver contacts per body part."""
    # Part 1: Human-wall penetration in narrow corridor (stationary/mocap diagnostic)
    # Spawn legally for r=0.25 m (y=+0.19 m, wall at +0.45 m -> +0.01 m margin for Baseline A),
    # then animate walk arm swing (+0.30 m lateral) so forearm_l physically overlaps north wall!
    cfg_wall = compose_config(
        REPO_ROOT / "configs",
        overrides=[
            "worlds=corridor",
            "worlds.width_m=0.90",
            "scenarios=head_on",
            "robots=mecanum_robot",
            "experiments=smoke",
            "experiments.terminate_on_contact=false",
            "scenarios.robot.initial_pose=[-3.0,0.0,0.0]",
            "scenarios.robot.goal=[3.0,0.0]",
            "scenarios.humans=[{id:human_01,initial_pose:[0.0,0.19,0.0],goal:[3.0,0.0]}]",
            "simulation.human_visuals=quaternius",
            "+simulation.human_collider_mode=articulated",
            "simulation.observation_sensors=[]",
        ],
    )
    adapter_w = MuJoCoAdapter(human_motion_enabled=False)
    engine_w = SimulationLifecycle(adapter_w, human_backend=None)
    try:
        engine_w.load(cfg_wall)
        engine_w.reset(seed=90204)
        # Switch to walk clip at t=0.54 s (wide lateral arm swing -> overlaps north wall y=+0.45 m)
        adapter_w.set_human_pose_controls(clip_overrides={"human_01": "walk"})
        adapter_w.refresh_human_pose(time_s=0.54)
        clr_w, details_w = adapter_w.measure_pose_dependent_clearance()
        # Step 1 tick to confirm MuJoCo solver generates ZERO human_wall contacts (mocap-static limit)
        truth_w = engine_w.get_ground_truth()
        step_w = engine_w.step(
            RobotAction(truth_w.robot.entity_id, Twist2D(0.0, 0.0, 0.0), truth_w.stamp.timestamp)
        )
        solver_hw_contacts = [c for c in step_w.contacts if c.kind == "human_wall"]
        assert len(solver_hw_contacts) == 0  # Confirmed MuJoCo mocap-static limitation
        assert clr_w.human_wall_m is not None and clr_w.human_wall_m < -0.01
        assert details_w["human_wall_closest_geoms"] is not None
        assert details_w["human_wall_closest_geoms"][0].startswith("hv/human_01/col_")
        wall_pen_evidence = {
            "solver_human_wall_contacts": len(solver_hw_contacts),
            "mj_geomDistance_human_wall_m": clr_w.human_wall_m,
            "penetration_depth_m": max(0.0, -clr_w.human_wall_m),
            "closest_geoms": list(details_w["human_wall_closest_geoms"]),
        }
    finally:
        engine_w.close()

    # Part 2: Robot physical contact with individual articulated body parts (foot_l / shin_l)
    # Place human at x=0.0 facing -X (yaw=pi) in walk peak stride (Foot.L extends to x = -0.53 m!)
    # Drive robot from x = -0.82 m toward +X (+0.45 m/s) under Baseline A vs Proposed B:
    def _drive_into_striding_human(collider_mode: str) -> dict[str, Any]:
        cfg_c = compose_config(
            REPO_ROOT / "configs",
            overrides=[
                "worlds=corridor",
                "worlds.width_m=2.0",
                "scenarios=head_on",
                "robots=mecanum_robot",
                "experiments=smoke",
                "experiments.terminate_on_contact=false",
                "scenarios.robot.initial_pose=[-0.82,0.0,0.0]",
                "scenarios.robot.goal=[2.0,0.0]",
                "scenarios.humans=[{id:human_01,initial_pose:[0.0,0.0,-3.141592653589793],goal:[-2.0,0.0]}]",
                "simulation.human_visuals=quaternius",
                f"+simulation.human_collider_mode={collider_mode}",
                "simulation.observation_sensors=[]",
            ],
        )
        ad = MuJoCoAdapter(human_motion_enabled=False)
        eng = SimulationLifecycle(ad, human_backend=None)
        try:
            eng.load(cfg_c)
            eng.reset(seed=90205)
            # Freeze human at exact walk peak stride (t = 5/24 s = 0.20833 s) where Foot.L is forward!
            ad.set_human_pose_controls(clip_overrides={"human_01": "walk"})
            first_contact_tick = None
            first_contact_robot_x = None
            hit_human_geoms: set[str] = set()
            for tick in range(25):
                # Hold exact peak stride frame #5 (t = 0.20833 s) for deterministic contact test
                ad.refresh_human_pose(time_s=5.0 / 24.0)
                tr = eng.get_ground_truth()
                res = eng.step(
                    RobotAction(tr.robot.entity_id, Twist2D(0.45, 0.0, 0.0), tr.stamp.timestamp)
                )
                rh_events = [c for c in res.contacts if c.kind == "robot_human"]
                if rh_events:
                    if first_contact_tick is None:
                        first_contact_tick = tick
                        first_contact_robot_x = res.ground_truth.robot.pose.x
                    for d in ad.last_contact_details:
                        for g in (d["geom1"], d["geom2"]):
                            if "human_01" in g:
                                hit_human_geoms.add(g)
                    break
            return {
                "first_contact_tick": first_contact_tick,
                "first_contact_robot_x_m": first_contact_robot_x,
                "hit_human_geoms": sorted(hit_human_geoms),
            }
        finally:
            eng.close()

    hit_a = _drive_into_striding_human("fixed_cylinder")
    hit_b = _drive_into_striding_human("articulated")

    # Under Proposed B, robot physically collides with outstretched foot_l / shin_l MUCH EARLIER
    # (farther from root center!) than under Baseline A fixed cylinder (which passes straight through Foot.L)!
    assert hit_a["first_contact_tick"] is not None
    assert hit_b["first_contact_tick"] is not None
    assert hit_b["first_contact_robot_x_m"] < hit_a["first_contact_robot_x_m"] - 0.12
    assert any(g.startswith("hv/human_01/col_") for g in hit_b["hit_human_geoms"])
    assert hit_a["hit_human_geoms"] == ["human_01/collision"]

    _emit(
        "t04_mocap_limits_and_body_part_contacts",
        {
            "human_wall_penetration": wall_pen_evidence,
            "robot_vs_striding_human": {
                "baseline_a": hit_a,
                "proposed_b": hit_b,
            },
        },
    )


def test_t05_multimodal_depth_lidar_bev_synchronization(egl):
    """T05: Verify Depth (zero collider leak), LiDAR (hits articulated limbs), and pose-dependent GT BEV."""
    gt_cfg = load_gt_primitives_config(GT_YAML)

    def _capture_at_peak_stride(collider_mode: str, yaw_deg: float) -> dict[str, Any]:
        sess = HumanGeometrySession(
            "V01", enable_sensors=True, collider_mode=collider_mode
        )
        try:
            sess.reset()
            sess.active_animation_name = "walk"
            sess.diagnostic_yaw_override_deg = yaw_deg
            sess.jump_to_peak_overhang_frame()
            _, clean_depth = sess.adapter._depth.capture(sess.model, sess.data, 0)
            _, clean_lidar = sess.adapter._lidar.capture(sess.model, sess.data, 0)
            hit_ids = sess.adapter._lidar.last_hit_geom_ids
            hit_human_geom_names = sorted(
                {
                    sess.model.geom(gid).name
                    for gid in hit_ids
                    if gid >= 0 and "human_01" in sess.model.geom(gid).name
                }
            )
            prims = (
                sess.adapter.export_human_collider_primitives()
                if collider_mode == "articulated"
                else None
            )
            gt = extract_gt_tick(
                sess.engine.get_ground_truth(),
                sess.engine._loaded.collision,
                gt_config=gt_cfg,
                robot_radius_m=float(sess.config.robots.radius_m),
                human_radius_m=float(sess.config.scenarios.human_profile.radius_m),
                anchor_pose=sess.engine.get_ground_truth().humans[0].pose,
                human_collider_primitives=prims,
            )
            # Find minimum LiDAR range over rays that actually hit human_01
            l_vals = np.asarray(clean_lidar.payload.values, dtype=np.float64)
            human_ray_ranges = [
                float(l_vals[i])
                for i, gid in enumerate(hit_ids)
                if gid >= 0 and "human_01" in sess.model.geom(gid).name and l_vals[i] > 0
            ]
            d_arr = np.asarray(clean_depth.payload.values, dtype=np.float32).reshape(
                clean_depth.payload.shape
            )
            d_val = np.asarray(clean_depth.payload.valid_mask, dtype=bool).reshape(
                clean_depth.payload.shape
            )
            h, w = d_arr.shape
            roi = d_arr[h // 4 : int(h * 0.65), w // 3 : 2 * w // 3]
            roi_v = d_val[h // 4 : int(h * 0.65), w // 3 : 2 * w // 3]
            return {
                "clean_depth_values": clean_depth.payload.values,
                "depth_min_human_m": float(roi[roi_v].min()),
                "lidar_human_hit_count": len(human_ray_ranges),
                "lidar_human_min_range_m": min(human_ray_ranges) if human_ray_ranges else None,
                "lidar_hit_geom_names": hit_human_geom_names,
                "gt_bev_shape": list(gt["bev"]["gt_bev_occupancy"].shape),
                "gt_bev_dtype": str(gt["bev"]["gt_bev_occupancy"].dtype),
                "gt_bev_human_cells": int(
                    gt["bev"]["qa_bev_layers"]["dynamic_human_occupancy"].sum()
                ),
                "gt_bev_human_mask": gt["bev"]["qa_bev_layers"]["dynamic_human_occupancy"],
            }
        finally:
            sess.close()

    a_180 = _capture_at_peak_stride("fixed_cylinder", 180.0)
    b_180 = _capture_at_peak_stride("articulated", 180.0)
    b_90 = _capture_at_peak_stride("articulated", 90.0)

    # 1. Depth camera must have ZERO collider leakage (bit-exact clean depth between A and B!)
    assert a_180["clean_depth_values"] == b_180["clean_depth_values"]

    # 2. LiDAR hits articulated leg/foot collider(s) in Proposed B — MUCH closer to Depth than Baseline A!
    assert a_180["lidar_hit_geom_names"] == ["human_01/collision"]
    assert all(g.startswith("hv/human_01/col_") for g in b_180["lidar_hit_geom_names"])
    assert b_180["lidar_human_min_range_m"] is not None
    assert a_180["lidar_human_min_range_m"] is not None
    # Outstretched front shin/foot at z=0.20 m is closer to robot than legacy cylinder (-0.25 m)
    assert b_180["lidar_human_min_range_m"] < a_180["lidar_human_min_range_m"] - 0.08

    # 3. GT BEV matches researcher-approved D10 schema (120x120 uint8 multi-class @ 0.05 m/cell)
    # while reflecting rotated articulated pose!
    assert b_180["gt_bev_shape"] == [120, 120] and b_180["gt_bev_dtype"] == "uint8"
    assert not np.array_equal(b_180["gt_bev_human_mask"], b_90["gt_bev_human_mask"])
    assert not np.array_equal(a_180["gt_bev_human_mask"], b_180["gt_bev_human_mask"])

    _emit(
        "t05_multimodal_synchronization",
        {
            "depth_bit_exact_no_collider_leak": True,
            "baseline_a_180": {
                k: v for k, v in a_180.items() if k not in ("clean_depth_values", "gt_bev_human_mask")
            },
            "proposed_b_180": {
                k: v for k, v in b_180.items() if k not in ("clean_depth_values", "gt_bev_human_mask")
            },
            "proposed_b_90": {
                k: v for k, v in b_90.items() if k not in ("clean_depth_values", "gt_bev_human_mask")
            },
        },
    )


@requires_native_jupedsim
def test_t06_corridors_doorway_backends_and_compute_cost():
    """T06: Full A vs B comparison across 0.90/1.20/2.10 m corridors, doorway, 4 backends, and ms/tick."""

    def _benchmark_run(
        case_id: str, backend_id: str, collider_mode: str, ticks: int = 80
    ) -> dict[str, Any]:
        sess = HumanGeometrySession(
            case_id,
            backend_override=backend_id,
            enable_sensors=False,
            human_visuals="quaternius",
            collider_mode=collider_mode,
            terminate_on_contact=False,
            seed=90260,
        )
        try:
            sess.reset()
            min_rh = float("inf")
            min_hw = float("inf")
            rh_contacts = 0
            blocked_substeps = 0
            hit_parts: set[str] = set()
            t0 = perf_counter()
            steps_done = 0
            for _ in range(ticks):
                res = sess.step()
                steps_done += 1
                if res.clearance.robot_human_m is not None:
                    min_rh = min(min_rh, res.clearance.robot_human_m)
                if res.clearance.human_wall_m is not None:
                    min_hw = min(min_hw, res.clearance.human_wall_m)
                if any(c.kind == "robot_human" for c in res.contacts):
                    rh_contacts += 1
                    for d in sess.adapter.last_contact_details:
                        for g in (d["geom1"], d["geom2"]):
                            if "human" in g:
                                hit_parts.add(g)
                blocked_substeps += res.human_motion_blocked_substeps
                if res.terminated or res.truncated:
                    break
            elapsed_ms = (perf_counter() - t0) * 1000.0
            final_truth = sess.engine.get_ground_truth()
            return {
                "steps_executed": steps_done,
                "min_robot_human_clearance_m": None if min_rh == float("inf") else min_rh,
                "min_human_wall_clearance_m": None if min_hw == float("inf") else min_hw,
                "robot_human_contact_ticks": rh_contacts,
                "contact_human_geoms": sorted(hit_parts),
                "blocked_substeps": blocked_substeps,
                "final_human_xy_m": [
                    final_truth.humans[0].pose.x,
                    final_truth.humans[0].pose.y,
                ],
                "final_robot_xy_m": [
                    final_truth.robot.pose.x,
                    final_truth.robot.pose.y,
                ],
                "wall_clock_total_ms": elapsed_ms,
                "ms_per_tick": elapsed_ms / max(steps_done, 1),
            }
        finally:
            sess.close()

    corridor_results: dict[str, Any] = {}
    for case_id, label in (
        ("V03", "corridor_210_orca"),
        ("V04", "corridor_120_orca"),
        ("V05", "corridor_090_orca"),
        ("V06", "doorway_090_orca"),
    ):
        res_a = _benchmark_run(case_id, "orca", "fixed_cylinder", ticks=100)
        res_b = _benchmark_run(case_id, "orca", "articulated", ticks=100)
        assert res_a["steps_executed"] > 0 and res_b["steps_executed"] > 0
        # PoseDependentMotionGuard must keep human_wall_m non-penetrating across every corridor
        assert res_b["min_human_wall_clearance_m"] >= -1e-4
        corridor_results[label] = {
            "baseline_a": res_a,
            "proposed_b": res_b,
            "cost_ratio_b_over_a": res_b["ms_per_tick"] / max(res_a["ms_per_tick"], 1e-6),
        }

    backend_results: dict[str, Any] = {}
    for backend_id in NATIVE_BACKENDS:
        res_a = _benchmark_run("V07", backend_id, "fixed_cylinder", ticks=80)
        res_b = _benchmark_run("V07", backend_id, "articulated", ticks=80)
        assert res_a["steps_executed"] > 0 and res_b["steps_executed"] > 0
        assert res_b["min_human_wall_clearance_m"] >= -1e-4
        backend_results[backend_id] = {
            "baseline_a": res_a,
            "proposed_b": res_b,
            "cost_ratio_b_over_a": res_b["ms_per_tick"] / max(res_a["ms_per_tick"], 1e-6),
        }

    _emit(
        "t06_corridors_backends_and_cost",
        {
            "corridors": corridor_results,
            "backends_120m": backend_results,
        },
    )


def test_t07_closed_loop_step_slide_rotate_articulated_narrow_corridor():
    """T07 (D13): Closed-loop H1 step_slide_rotate drives articulated shoulder yaw in a 1.20 m corridor."""
    from math import pi

    from narrow_nav.dataset.cooperation import (
        build_cooperation_runtime_config,
        load_cooperation_config,
        resolve_cooperation_settings,
    )
    from narrow_nav.humans.registry import create_human_backend

    catalog_path = REPO_ROOT / "runs/task_09_01_local/catalog.json"
    catalog = json.loads(catalog_path.read_text(encoding="utf-8"))
    case = next(c for c in catalog["cases"] if c["case_id"] == "fa_head_on_w120")
    coop_cfg = load_cooperation_config(REPO_ROOT / "configs/dataset/cooperation_v1.yaml")
    gt_cfg = load_gt_primitives_config(GT_YAML)

    coop_block, prov = resolve_cooperation_settings(
        coop_cfg,
        case,
        backend_id="orca",
        episode_seed=90299,
        reaction_classes="H1",
        variants="step_slide_rotate",
        human_collider_mode="articulated",
    )
    rt = build_cooperation_runtime_config(
        case,
        backend_id="orca",
        episode_seed=90299,
        cooperation_block=coop_block,
        terminate_on_contact=False,
        human_collider_mode="articulated",
    )

    backend = create_human_backend("orca")
    adapter = MuJoCoAdapter(human_motion_enabled=True)
    engine = SimulationLifecycle(adapter, human_backend=backend)
    try:
        engine.load(rt)
        engine.reset(seed=90299)
        initial_width_y = adapter.measure_human_lateral_widths((0.0, 1.0))["human_01"]["width_m"]
        rotated_ticks = 0
        min_rotated_width_y = float("inf")
        min_hw_clearance = float("inf")
        observed_yaw_offsets: list[float] = []
        bev_during_rotation = None

        for _ in range(90):
            truth = engine.get_ground_truth()
            res = engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(0.35, 0.0, 0.0), truth.stamp.timestamp)
            )
            if res.clearance.human_wall_m is not None:
                min_hw_clearance = min(min_hw_clearance, res.clearance.human_wall_m)
            intents = backend.behavior.last_intents if backend.behavior is not None else ()
            if intents and intents[0].reaction == "step_slide_rotate":
                rotated_ticks += 1
                yaw_off = abs(float(intents[0].shoulder_yaw_offset_rad))
                observed_yaw_offsets.append(yaw_off)
                assert abs(adapter._human_yaw_offsets.get("human_01", 0.0)) == pytest.approx(
                    pi / 2.0, abs=1e-6
                )
                w_y = adapter.measure_human_lateral_widths((0.0, 1.0))["human_01"]["width_m"]
                min_rotated_width_y = min(min_rotated_width_y, w_y)
                if bev_during_rotation is None:
                    bev_during_rotation = extract_gt_tick(
                        res.ground_truth,
                        engine._loaded.collision,
                        gt_config=gt_cfg,
                        robot_radius_m=engine._loaded.world.scene.robot.radius_m,
                        human_radius_m=float(rt.scenarios.human_profile.radius_m),
                        step_result=res,
                        actor_provenance=prov,
                        backend_id="orca",
                        human_collider_primitives=adapter.export_human_collider_primitives(),
                    )["bev"]
            if res.terminated or res.truncated:
                break

        assert rotated_ticks >= 5
        assert max(observed_yaw_offsets) == pytest.approx(pi / 2.0, abs=1e-6)
        assert min_hw_clearance >= -1e-4
        assert min_rotated_width_y < initial_width_y
        assert bev_during_rotation is not None
        assert bev_during_rotation["gt_bev_occupancy"].shape == (120, 120)
        assert int((bev_during_rotation["gt_bev_occupancy"] == 3).sum()) > 20
        assert int((bev_during_rotation["gt_bev_occupancy"] == 1).sum()) > 100

        _emit(
            "t07_closed_loop_step_slide_rotate",
            {
                "case_id": "fa_head_on_w120",
                "backend": "orca",
                "reaction_class": "H1",
                "variant": "step_slide_rotate",
                "rotated_ticks": rotated_ticks,
                "initial_width_y_m": initial_width_y,
                "min_rotated_width_y_m": min_rotated_width_y,
                "min_human_wall_clearance_m": min_hw_clearance,
                "bev_shape": list(bev_during_rotation["gt_bev_occupancy"].shape),
            },
        )
    finally:
        engine.close()
