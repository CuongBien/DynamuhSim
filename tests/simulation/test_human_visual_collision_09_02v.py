"""TASK 09.02V Required Tests (T01-T07) for Human Visual-Collision Diagnostics.

T08 (regression across previously accepted suites) is verified via pytest execution.
"""

from __future__ import annotations

import json
import os
from math import isclose
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.types import Twist2D
from narrow_nav.dataset.ground_truth import extract_gt_tick, load_gt_primitives_config
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.simulation.depth_config import DEPTH_SENSOR_ID
from narrow_nav.simulation.lidar_config import LIDAR_SENSOR_ID
from narrow_nav.simulation.mujoco.human_geometry_diagnostics import (
    NATIVE_BACKENDS,
    REPO_ROOT,
    VIEW_MODES,
    HumanGeometrySession,
    analyze_character_envelopes,
    build_case_config,
    render_offscreen_frame,
)
from narrow_nav.simulation.mujoco_engine import MuJoCoEngine
from narrow_nav.visualization.human_bundle import load_character
from tests.native_jupedsim import requires_native_jupedsim

GT_YAML = REPO_ROOT / "configs/dataset/gt_primitives_v1.yaml"


def _emit(name: str, payload: dict[str, Any]) -> None:
    out_dir = os.environ.get("NARROW_NAV_09_02V_EVIDENCE")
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


def test_t01_collider_dimensions_from_compiled_mujoco():
    """T01: Verify exact human physical collider radius, diameter, height, group, and masks."""
    sess = HumanGeometrySession("V01", enable_sensors=False)
    try:
        sess.reset()
        geom = sess.model.geom("human_01/collision")
        assert int(geom.type[0]) == int(mujoco.mjtGeom.mjGEOM_CYLINDER)
        radius_m = float(geom.size[0])
        half_height_m = float(geom.size[1])
        height_m = 2.0 * half_height_m
        pos = [float(v) for v in geom.pos]
        assert isclose(radius_m, 0.25, abs_tol=1e-9)
        assert isclose(2.0 * radius_m, 0.50, abs_tol=1e-9)
        assert isclose(height_m, 1.70, abs_tol=1e-9)
        assert isclose(pos[2], 0.85, abs_tol=1e-9)
        assert int(geom.group[0]) == 3
        assert int(geom.contype[0]) == 8
        assert int(geom.conaffinity[0]) == 2

        _emit(
            "t01_collider_dimensions",
            {
                "radius_m": radius_m,
                "diameter_m": 2.0 * radius_m,
                "height_m": height_m,
                "pos_m": pos,
                "group": int(geom.group[0]),
                "contype": int(geom.contype[0]),
                "conaffinity": int(geom.conaffinity[0]),
            },
        )
    finally:
        sess.close()


def test_t02_transform_consistency_mesh_skeleton_local_world():
    """T02: Verify mesh scale, unit conversion, bind pose height, zero root XY drift, and MuJoCo skin alignment."""
    audit = analyze_character_envelopes(REPO_ROOT)
    for cname, expected_h in (("casual_male", 1.75), ("casual_female", 1.65)):
        c = audit["characters"][cname]
        assert isclose(c["manifest_height_m"], expected_h, abs_tol=1e-6)
        assert isclose(c["bind_pose"]["height_m"], expected_h, abs_tol=1e-3)
        assert isclose(c["bind_pose"]["z_bounds_m"][0], 0.0, abs_tol=1e-4)
        for clip_name in ("idle", "walk", "run"):
            clip = c["clips"][clip_name]
            assert clip["max_removed_xy_m"] == 0.0
            assert clip["root_bone_max_xy_m"] < 1e-9

    # Compiled MuJoCo model matches character.npz vertex count and root XY pose exactly
    sess = HumanGeometrySession("V01", enable_sensors=False)
    try:
        sess.reset()
        ch_male = load_character(REPO_ROOT / "sim/mujoco/assets/humans/casual_male")
        assert sess.model.nskin == len(ch_male.parts)
        assert sess.model.nskinvert == sum(len(p.vertices) for p in ch_male.parts)
        assert all(int(g) == 0 for g in sess.model.skin_group)
        h_id = sess.model.body("human_01").id
        b0_id = sess.model.body("hv/human_01/bone_0").id
        np.testing.assert_allclose(
            sess.data.xpos[h_id, :2], sess.data.xpos[b0_id, :2], atol=1e-6
        )
        _emit(
            "t02_transform_consistency",
            {
                "male_bind_height_m": audit["characters"]["casual_male"]["bind_pose"]["height_m"],
                "female_bind_height_m": audit["characters"]["casual_female"]["bind_pose"]["height_m"],
                "mujoco_nskin": int(sess.model.nskin),
                "mujoco_nskinvert": int(sess.model.nskinvert),
                "root_xy_aligned": True,
            },
        )
    finally:
        sess.close()


def test_t03_animation_envelope_and_peak_overhang_frame():
    """T03: Audit all keyframes of idle/walk/run for male & female and isolate exact peak overhang frames."""
    audit = analyze_character_envelopes(REPO_ROOT)

    male_walk = audit["characters"]["casual_male"]["clips"]["walk"]
    female_walk = audit["characters"]["casual_female"]["clips"]["walk"]
    male_run = audit["characters"]["casual_male"]["clips"]["run"]
    male_idle = audit["characters"]["casual_male"]["clips"]["idle"]

    # Confirm exact reproduction of TASK 09.02 T10 peak overhang at keyframe #5 (Foot.L forward stride)
    assert male_walk["peak_overhang_frame"]["frame_index"] == 5
    assert isclose(male_walk["peak_overhang_frame"]["max_xy_radius_m"], 0.541450, abs_tol=1e-4)
    assert male_walk["peak_overhang_frame"]["peak_bone"] == "Foot.L"
    assert male_walk["peak_overhang_frame"]["peak_vertex_xyz_m"][0] > 0.50  # forward +X stride

    assert female_walk["peak_overhang_frame"]["frame_index"] == 5
    assert isclose(female_walk["peak_overhang_frame"]["max_xy_radius_m"], 0.533886, abs_tol=1e-4)
    assert female_walk["peak_overhang_frame"]["peak_bone"] == "Foot.L"

    # Separate longitudinal stride (X) from lateral shoulder/arm width (Y)
    assert male_walk["peak_overhang_frame"]["width_x_m"] > 0.85
    assert male_walk["max_lateral_width_frame"]["width_y_m"] < 0.65
    assert male_idle["peak_overhang_frame"]["overhang_m"] < 0.04
    assert male_run["peak_overhang_frame"]["frame_index"] == 10
    assert male_run["peak_overhang_frame"]["max_xy_radius_m"] > 0.75

    # Temporal envelope span along X exceeds any single instantaneous frame span
    assert (
        male_walk["temporal_envelope"]["x_span_m"]
        > male_walk["peak_overhang_frame"]["width_x_m"]
    )
    _emit(
        "t03_animation_envelope",
        {
            "male_walk_peak": male_walk["peak_overhang_frame"],
            "female_walk_peak": female_walk["peak_overhang_frame"],
            "male_run_peak": male_run["peak_overhang_frame"],
            "male_idle_peak": male_idle["peak_overhang_frame"],
            "male_walk_temporal_envelope": male_walk["temporal_envelope"],
        },
    )


def test_t04_visual_collision_overlay_and_rotation_rendering(egl):
    """T04: Verify Visual Only, Collision Only, Overlay, Top-down, and yaw rotation produce distinct valid renders."""
    sess = HumanGeometrySession("V02", enable_sensors=True)
    try:
        sess.reset()
        sess.active_animation_name = "walk"
        peak_fi = sess.jump_to_peak_overhang_frame()
        assert peak_fi == 5

        renders = {}
        for mode in VIEW_MODES:
            img, meas, _ = render_offscreen_frame(
                sess, view_mode=mode, camera_preset="perspective", width=480, height=320
            )
            assert img.shape == (320, 480, 3) and img.dtype == np.uint8
            assert float(img.std()) > 5.0
            renders[mode] = img
            assert len(meas) == 1
            assert isclose(meas[0].visual_max_xy_radius_m, 0.541450, abs_tol=1e-3)

        # Modes must differ visually (skin hidden in collision_only, cylinder added in overlay)
        assert not np.array_equal(renders["visual_only"], renders["collision_only"])
        assert not np.array_equal(renders["visual_only"], renders["overlay"])

        # Diagnostic yaw override 0 -> 90 deg rotates visual pose while physical collider width stays 0.50 m
        sess.diagnostic_yaw_override_deg = 90.0
        sess.apply_isolated_pose()
        img_90, meas_90, _ = render_offscreen_frame(
            sess, view_mode="overlay", camera_preset="top_down", width=480, height=320
        )
        assert img_90.shape == (320, 480, 3)
        assert isclose(meas_90[0].collider_width_m, 0.50, abs_tol=1e-9)
        assert isclose(meas_90[0].human_yaw_rad, np.pi / 2.0, abs_tol=1e-6)
        _emit(
            "t04_overlay_rendering",
            {
                "modes_distinct": True,
                "yaw_90_collider_width_m": meas_90[0].collider_width_m,
                "yaw_90_visual_max_xy_radius_m": meas_90[0].visual_max_xy_radius_m,
            },
        )
    finally:
        sess.close()


def test_t05_depth_lidar_bev_geometric_consistency(egl):
    """T05: Contrast Depth (sees Quaternius skin), LiDAR (sees r=0.25m collider), and GT BEV (r=0.25m) on same tick."""
    # Place isolated walking human at x=0.0 facing robot (-X, yaw=pi) at peak stride frame #5
    # so Foot.L extends +0.531 m toward robot at x=-3.2!
    # Robot depth_camera optical center is centered at x = -3.200 m (0.50 m above floor, +5 deg upward pitch).
    # Robot base_scan_origin is at x = -3.2 + 0.070 = -3.130 m.
    sess = HumanGeometrySession("V01", enable_sensors=True, human_visuals="quaternius")
    try:
        sess.reset()
        sess.active_animation_name = "walk"
        sess.diagnostic_yaw_override_deg = 180.0  # facing directly toward robot at -X
        sess.jump_to_peak_overhang_frame()

        # Re-capture synchronized sensors at this exact pose via offscreen View 5
        img_v5, _meas, bundle = render_offscreen_frame(
            sess, view_mode="overlay", camera_preset="perspective", include_view5=True, width=640, height=480
        )
        assert img_v5.ndim == 3 and img_v5.shape[2] == 3
        assert bundle is not None

        # 1. LiDAR ray 0 (+X from base_scan_origin at -3.135 m) hits physical cylinder at x = -0.25 m -> ~2.885 m
        # Re-run mj_multiRay directly via adapter._lidar at current pose to verify exact same-tick raycast
        _lidar_sample, clean_lidar = sess.adapter._lidar.capture(
            sess.model, sess.data, 0
        )
        lidar_ray0_m = float(clean_lidar.payload.values[0])
        expected_lidar_m = (0.0 - 0.25) - (-3.2 + 0.070)  # 2.880 m
        assert isclose(lidar_ray0_m, expected_lidar_m, abs_tol=0.01)

        # 2. Depth camera (optical center at -3.227 m) sees Quaternius Foot.L protruding to x = -0.531 m!
        # Direct clean depth from bundle["clean_depth_m"] (or direct depth capture at current pose)
        _, clean_depth_now = sess.adapter._depth.capture(sess.model, sess.data, 0)
        d_arr = np.asarray(clean_depth_now.payload.values, dtype=np.float32).reshape(
            clean_depth_now.payload.shape
        )
        d_val = np.asarray(clean_depth_now.payload.valid_mask, dtype=bool).reshape(
            clean_depth_now.payload.shape
        )
        # Center band strictly above the floor plane (rows 0.25h..0.65h) capturing the outstretched Foot.L/leg
        h, w = d_arr.shape
        human_roi = d_arr[h // 4 : int(h * 0.65), w // 3 : 2 * w // 3]
        human_roi_v = d_val[h // 4 : int(h * 0.65), w // 3 : 2 * w // 3]
        depth_nearest_human_m = float(human_roi[human_roi_v].min())
        # Physical cylinder front surface distance from optical center (-3.200 -> -0.25) is 2.950 m;
        # Quaternius outstretched Foot.L at x=-0.531 m gives optical Z ~ 2.67 m (< 2.950 m by ~0.28 m!).
        expected_cylinder_depth_m = (0.0 - 0.25) - (-3.2)  # 2.950 m
        assert depth_nearest_human_m < expected_cylinder_depth_m - 0.10

        # 3. GT BEV represents physical disc r=0.25 m (area ~ 78.5 cells at D10 0.05 m/cell, 120x120)
        # Anchor at human so human is inside 6x6 m grid
        gt_at_human = extract_gt_tick(
            sess.engine.get_ground_truth(),
            sess.engine._loaded.collision,
            gt_config=load_gt_primitives_config(GT_YAML),
            robot_radius_m=float(sess.config.robots.radius_m),
            human_radius_m=float(sess.config.scenarios.human_profile.radius_m),
            anchor_pose=sess.engine.get_ground_truth().humans[0].pose,
        )
        bev_human_cells = int(gt_at_human["bev"]["qa_bev_layers"]["dynamic_human_occupancy"].sum())
        assert 70 <= bev_human_cells <= 88

        _emit(
            "t05_depth_lidar_bev_consistency",
            {
                "lidar_ray0_m": lidar_ray0_m,
                "expected_cylinder_lidar_m": expected_lidar_m,
                "depth_nearest_quaternius_m": depth_nearest_human_m,
                "expected_cylinder_depth_m": expected_cylinder_depth_m,
                "depth_vs_cylinder_delta_m": depth_nearest_human_m - expected_cylinder_depth_m,
                "bev_human_cells_at_075m": bev_human_cells,
                "explanation": (
                    "Depth renders Quaternius skin (group 3 hidden), LiDAR mj_multiRay hits "
                    "physical cylinder (group 3, ignores skins), and GT BEV rasterizes r=0.25m disc."
                ),
            },
        )
    finally:
        sess.close()


@requires_native_jupedsim
def test_t06_narrow_corridor_interaction_and_backends():
    """T06: Measure visual overlap, physical contact, and clearances on 2.10 m, 1.20 m, 0.90 m & 4 backends."""
    results = {}
    for case_id in ("V03", "V04", "V05", "V06"):
        sess = HumanGeometrySession(
            case_id,
            backend_override="orca",
            enable_sensors=False,
            human_visuals="quaternius",
            terminate_on_contact=False,
        )
        try:
            sess.reset()
            min_phys = float("inf")
            min_vis = float("inf")
            min_vis_z = float("inf")
            contacts = 0
            vis_ov_no_contact = 0
            vis_wall_ov = 0
            for _ in range(sess.spec.max_ticks):
                res = sess.step()
                meas, _ = sess.current_measurements_and_overlays()
                m = meas[0]
                if m.robot_human_physical_clearance_m is not None:
                    min_phys = min(min_phys, m.robot_human_physical_clearance_m)
                if m.robot_human_visual_clearance_m is not None:
                    min_vis = min(min_vis, m.robot_human_visual_clearance_m)
                if m.robot_human_visual_clearance_z_band_m is not None:
                    min_vis_z = min(min_vis_z, m.robot_human_visual_clearance_z_band_m)
                if m.robot_human_contact:
                    contacts += 1
                if (
                    m.robot_human_visual_clearance_m is not None
                    and m.robot_human_visual_clearance_m < 0.0
                    and not m.robot_human_contact
                ):
                    vis_ov_no_contact += 1
                if m.visual_wall_overlap:
                    vis_wall_ov += 1
                if res.terminated or res.truncated:
                    break
            results[case_id] = {
                "min_physical_clearance_m": min_phys,
                "min_visual_clearance_m": min_vis,
                "min_visual_clearance_z_band_m": min_vis_z,
                "physical_contact_ticks": contacts,
                "visual_overlap_without_contact_ticks": vis_ov_no_contact,
                "visual_wall_overlap_ticks": vis_wall_ov,
            }
        finally:
            sess.close()

    # Cross-backend smoke on V07 (all 4 native backends execute cleanly without dummy substitution)
    backends_ok = {}
    for backend_id in NATIVE_BACKENDS:
        sess = HumanGeometrySession(
            "V07",
            backend_override=backend_id,
            enable_sensors=False,
            human_visuals="quaternius",
            terminate_on_contact=False,
        )
        try:
            sess.reset()
            for _ in range(30):
                sess.step()
            meas, _ = sess.current_measurements_and_overlays()
            backends_ok[backend_id] = {
                "human_backend_id": sess.engine.get_metadata().human_backend_id,
                "human_x_m": meas[0].human_pose[0],
                "visual_max_xy_radius_m": meas[0].visual_max_xy_radius_m,
            }
            assert sess.engine.get_metadata().human_backend_id == backend_id
        finally:
            sess.close()

    results["V07_backends"] = backends_ok
    _emit("t06_narrow_corridor_interaction", results)


def test_t07_viewer_non_interference(egl):
    """T07: Diagnostic session + overlays + View 5 rendering produce bit-exact physics, sensors, and GT."""
    cfg, backend_id, spec = build_case_config(
        "V04",
        backend_override="orca",
        enable_sensors=True,
        human_visuals="quaternius",
        terminate_on_contact=False,
        seed=90207,
    )
    gt_cfg = load_gt_primitives_config(GT_YAML)

    # Baseline: pure official MuJoCoEngine without any diagnostic session or overlay
    base_engine = MuJoCoEngine(human_backend=create_human_backend(backend_id))
    base_traces = []
    try:
        base_engine.load(cfg)
        base_engine.reset(seed=90207)
        for _ in range(15):
            truth = base_engine.get_ground_truth()
            step = base_engine.step(
                RobotAction(truth.robot.entity_id, Twist2D(*spec.robot_twist), truth.stamp.timestamp)
            )
            gt = extract_gt_tick(
                step.ground_truth,
                base_engine._loaded.collision,
                gt_config=gt_cfg,
                robot_radius_m=float(cfg.robots.radius_m),
                human_radius_m=float(cfg.scenarios.human_profile.radius_m),
                step_result=step,
                clean_depth_frames=base_engine.get_clean_depth(),
                clean_lidar_scans=base_engine.get_clean_lidar(),
            )
            d_slot = next(s for s in step.observation.sensors if s.sensor_id == DEPTH_SENSOR_ID)
            l_slot = next(s for s in step.observation.sensors if s.sensor_id == LIDAR_SENSOR_ID)
            base_traces.append(
                (
                    (step.ground_truth.robot.pose.x, step.ground_truth.robot.pose.y, step.ground_truth.robot.pose.yaw),
                    tuple((h.pose.x, h.pose.y, h.pose.yaw) for h in step.ground_truth.humans),
                    tuple((c.time_ns, c.kind, c.first_id, c.second_id) for c in step.contacts),
                    d_slot.sample.payload.values if d_slot.sample else None,
                    l_slot.sample.payload.values if l_slot.sample else None,
                    gt["bev"]["gt_bev_occupancy"].tobytes(),
                )
            )
    finally:
        base_engine.close()

    # Diagnostic session with full overlays + View 5 rendering invoked mid-episode
    sess = HumanGeometrySession(
        "V04",
        backend_override="orca",
        enable_sensors=True,
        human_visuals="quaternius",
        terminate_on_contact=False,
        seed=90207,
    )
    diag_traces = []
    try:
        sess.reset()
        for idx in range(15):
            step = sess.step()
            # Run diagnostic measurements and offscreen overlay rendering at multiple ticks
            sess.current_measurements_and_overlays()
            if idx in (0, 7, 14):
                render_offscreen_frame(
                    sess,
                    view_mode="overlay",
                    camera_preset="perspective",
                    include_view5=True,
                    width=480,
                    height=320,
                )
            gt = extract_gt_tick(
                step.ground_truth,
                sess.engine._loaded.collision,
                gt_config=gt_cfg,
                robot_radius_m=float(cfg.robots.radius_m),
                human_radius_m=float(cfg.scenarios.human_profile.radius_m),
                step_result=step,
                clean_depth_frames=sess.engine.get_clean_depth(),
                clean_lidar_scans=sess.engine.get_clean_lidar(),
            )
            d_slot = next(s for s in step.observation.sensors if s.sensor_id == DEPTH_SENSOR_ID)
            l_slot = next(s for s in step.observation.sensors if s.sensor_id == LIDAR_SENSOR_ID)
            diag_traces.append(
                (
                    (step.ground_truth.robot.pose.x, step.ground_truth.robot.pose.y, step.ground_truth.robot.pose.yaw),
                    tuple((h.pose.x, h.pose.y, h.pose.yaw) for h in step.ground_truth.humans),
                    tuple((c.time_ns, c.kind, c.first_id, c.second_id) for c in step.contacts),
                    d_slot.sample.payload.values if d_slot.sample else None,
                    l_slot.sample.payload.values if l_slot.sample else None,
                    gt["bev"]["gt_bev_occupancy"].tobytes(),
                )
            )
    finally:
        sess.close()

    assert diag_traces == base_traces
    _emit("t07_non_interference", {"ticks_compared": len(base_traces), "bit_exact": True})
