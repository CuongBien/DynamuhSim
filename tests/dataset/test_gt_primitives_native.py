"""Native MuJoCo verification tests T01-T08 for TASK 09.03 GT & label primitives."""

from copy import deepcopy
from math import atan2, cos, pi, sin

import mujoco
import numpy as np
import pytest
from omegaconf import OmegaConf

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.types import Pose2D, Twist2D
from narrow_nav.dataset.cooperation import (
    build_cooperation_runtime_config,
    resolve_cooperation_settings,
)
from narrow_nav.dataset.ground_truth import (
    assert_policy_input_excludes_gt,
    export_policy_observation_bundle,
    extract_gt_tick,
    rasterize_gt_bev,
)
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.simulation.configuration import compose_config
from narrow_nav.simulation.mujoco_engine import MuJoCoEngine
from tests.native_jupedsim import requires_native_jupedsim


def _case(catalog, case_id):
    return next(case for case in catalog["cases"] if case["case_id"] == case_id)


def test_t01_gt_matches_native_mujoco_pose_and_velocity_with_nonzero_yaw(
    p1_catalog, cooperation_config, gt_primitives_config, emit_gt_evidence
):
    """T01: GT robot/human pose and body/world velocity match MuJoCo native at yaw != 0."""
    case = deepcopy(_case(p1_catalog, "fa_head_on_w210"))
    # Rotate robot initial yaw to +pi/4 so world vs robot_base frame transform is nontrivial.
    case["base_runtime_config"]["scenarios"]["robot"]["initial_pose"][2] = pi / 4.0
    coop, prov = resolve_cooperation_settings(
        cooperation_config, case, backend_id="orca", episode_seed=90301, reaction_classes="H1"
    )
    rt = build_cooperation_runtime_config(case, backend_id="orca", episode_seed=90301, cooperation_block=coop)
    backend = create_human_backend("orca")
    engine = MuJoCoEngine(human_backend=backend)
    try:
        engine.load(rt)
        obs = engine.reset()
        # Drive forward + strafe + rotate to produce nonzero yaw and 3-DOF twist.
        for _ in range(10):
            step = engine.step(RobotAction("robot", Twist2D(0.35, 0.15, 0.4), obs.stamp.timestamp))
            obs = step.observation

        adapter = engine._adapter
        model, data = adapter._model, adapter._data
        robot_bid = model.body("robot").id
        native_vel = np.empty(6, dtype=np.float64)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, robot_bid, native_vel, 0)
        native_xy = data.xpos[robot_bid, :2].tolist()
        native_yaw = atan2(float(data.xmat[robot_bid, 3]), float(data.xmat[robot_bid, 0]))
        c, s = cos(native_yaw), sin(native_yaw)
        native_body_vx = c * float(native_vel[3]) + s * float(native_vel[4])
        native_body_vy = -s * float(native_vel[3]) + c * float(native_vel[4])
        native_wz = float(native_vel[2])

        gt = extract_gt_tick(
            step.ground_truth,
            engine._loaded.collision,
            gt_config=gt_primitives_config,
            robot_radius_m=engine._loaded.world.scene.robot.radius_m,
            human_radius_m=rt.scenarios.human_profile.radius_m,
            step_result=step,
            actor_provenance=prov,
            backend_id="orca",
            desired_velocity_by_id=backend.last_desired_world,
        )
        assert abs(gt["robot"]["gt_robot_pose_world"][2]) > 0.5
        assert gt["robot"]["gt_robot_pose_world"] == pytest.approx([*native_xy, native_yaw], abs=1e-9)
        assert gt["robot"]["gt_robot_vel_body_inst"] == pytest.approx(
            [native_body_vx, native_body_vy, native_wz], abs=1e-9
        )
        assert gt["robot"]["gt_robot_vel_world_inst"] == pytest.approx(
            [float(native_vel[3]), float(native_vel[4]), native_wz], abs=1e-9
        )
        h_bid = model.body("human_01").id
        assert gt["humans"]["gt_human_state"][0, :2].tolist() == pytest.approx(
            data.xpos[h_bid, :2].tolist(), abs=1e-9
        )
        assert gt["humans"]["human_desired_motion"]["status"] == "available"
        assert gt["humans"]["human_desired_motion"]["valid_mask"][0]
        emit_gt_evidence(
            "t01_gt_vs_native",
            {
                "robot_pose_world": gt["robot"]["gt_robot_pose_world"],
                "robot_vel_body_inst": gt["robot"]["gt_robot_vel_body_inst"],
                "robot_vel_world_inst": gt["robot"]["gt_robot_vel_world_inst"],
                "native_robot_pose_world": [*native_xy, native_yaw],
                "max_pose_err_m": max(abs(a - b) for a, b in zip(gt["robot"]["gt_robot_pose_world"], [*native_xy, native_yaw], strict=True)),
            },
        )
    finally:
        engine.close()


@requires_native_jupedsim
def test_t02_instantaneous_vs_interval_executed_velocity(
    p1_catalog, cooperation_config, gt_primitives_config, emit_gt_evidence
):
    """T02: Instantaneous velocity at end-of-tick differs cleanly from interval-averaged executed velocity."""
    case = _case(p1_catalog, "fa_head_on_w210")
    coop, prov = resolve_cooperation_settings(
        cooperation_config, case, backend_id="sfm_jupedsim", episode_seed=90302, reaction_classes="H2"
    )
    rt = build_cooperation_runtime_config(case, backend_id="sfm_jupedsim", episode_seed=90302, cooperation_block=coop)
    engine = MuJoCoEngine(human_backend=create_human_backend("sfm_jupedsim"))
    try:
        engine.load(rt)
        obs = engine.reset()
        gt0 = engine.get_ground_truth()
        # Step 1 accelerates robot from 0 -> target vx=0.5 m/s over 50 ms.
        step = engine.step(RobotAction("robot", Twist2D(0.5, 0.0, 0.0), obs.stamp.timestamp))
        gt = extract_gt_tick(
            step.ground_truth,
            engine._loaded.collision,
            gt_config=gt_primitives_config,
            robot_radius_m=engine._loaded.world.scene.robot.radius_m,
            human_radius_m=rt.scenarios.human_profile.radius_m,
            step_result=step,
            actor_provenance=prov,
            backend_id="sfm_jupedsim",
        )
        inst_vx = gt["robot"]["gt_robot_vel_body_inst"][0]
        exec_vx = gt["robot"]["robot_executed_twist_body"][0]
        dt_s = 0.05
        expected_exec_vx = (step.ground_truth.robot.pose.x - gt0.robot.pose.x) / dt_s
        assert exec_vx == pytest.approx(expected_exec_vx, abs=1e-9)
        # During ramp-up from rest, end-of-tick instantaneous speed exceeds interval mean speed.
        assert inst_vx > exec_vx > 0.0
        assert gt["humans"]["human_desired_motion"]["status"] == "unavailable"
        assert not gt["humans"]["human_desired_motion"]["valid_mask"].any()
        emit_gt_evidence(
            "t02_inst_vs_executed",
            {
                "robot_inst_vx_mps": inst_vx,
                "robot_exec_vx_mps": exec_vx,
                "diff_mps": inst_vx - exec_vx,
                "sfm_desired_status": gt["humans"]["human_desired_motion"]["status"],
            },
        )
    finally:
        engine.close()


def test_t03_actor_id_group_and_padding_stability(
    p1_catalog, p1_catalog_without_d_env, cooperation_config, gt_primitives_config, emit_gt_evidence
):
    """T03: Stable lexicographical roster, group IDs, and padding masks across N=1, 2, 5.

    D-ENV E1 leaves no two-human case in the production catalog; N = 2 comes from the catalog
    compiled without the head-count rule (same runtime code path)."""
    evidence = {}
    for case_id, expected_n, source in (
        ("fa_head_on_w210", 1, p1_catalog),
        ("fa_head_on_w090", 2, p1_catalog_without_d_env),
        ("mg_small_group_w210", 5, p1_catalog),
    ):
        case = _case(source, case_id)
        coop, prov = resolve_cooperation_settings(
            cooperation_config, case, backend_id="orca", episode_seed=90303, reaction_classes="H2"
        )
        rt = build_cooperation_runtime_config(case, backend_id="orca", episode_seed=90303, cooperation_block=coop)
        backend = create_human_backend("orca")
        engine = MuJoCoEngine(human_backend=backend)
        try:
            engine.load(rt)
            obs = engine.reset()
            gt_reset = extract_gt_tick(
                engine.get_ground_truth(),
                engine._loaded.collision,
                gt_config=gt_primitives_config,
                robot_radius_m=engine._loaded.world.scene.robot.radius_m,
                human_radius_m=rt.scenarios.human_profile.radius_m,
                actor_provenance=prov,
                backend_id="orca",
                n_max=6,
            )
            step = engine.step(RobotAction("robot", Twist2D(0.0, 0.0, 0.0), obs.stamp.timestamp))
            gt_step = extract_gt_tick(
                step.ground_truth,
                engine._loaded.collision,
                gt_config=gt_primitives_config,
                robot_radius_m=engine._loaded.world.scene.robot.radius_m,
                human_radius_m=rt.scenarios.human_profile.radius_m,
                step_result=step,
                actor_provenance=prov,
                backend_id="orca",
                desired_velocity_by_id=backend.last_desired_world,
                n_max=6,
            )
            assert gt_reset["humans"]["human_actor_ids"] == gt_step["humans"]["human_actor_ids"]
            assert gt_step["humans"]["n_active"] == expected_n
            assert gt_step["humans"]["gt_human_state"].shape == (6, 4)
            assert gt_step["humans"]["human_valid_mask"].tolist() == [True] * expected_n + [False] * (6 - expected_n)
            # Padding rows remain zeroed and masked False
            assert np.all(gt_step["humans"]["gt_human_state"][expected_n:] == 0.0)
            if case_id == "mg_small_group_w210":
                assert gt_step["humans"]["human_group_ids"][:5] == ("group_01", "group_01", None, None, None)
            evidence[case_id] = {
                "n_active": expected_n,
                "actor_ids": list(gt_step["humans"]["human_actor_ids"]),
                "group_ids": list(gt_step["humans"]["human_group_ids"]),
                "valid_mask": gt_step["humans"]["human_valid_mask"].tolist(),
            }
        finally:
            engine.close()
    emit_gt_evidence("t03_actor_padding", evidence)


def test_t04_visibility_occluded_but_gt_valid_on_blind_corner(
    p1_catalog, cooperation_config, gt_primitives_config, emit_gt_evidence
):
    """T04: Occluded human behind blind corner has visibility=False while human_valid_mask=True."""
    case = _case(p1_catalog, "bc_blind_corner_w150")
    coop, prov = resolve_cooperation_settings(
        cooperation_config, case, backend_id="orca", episode_seed=90304, reaction_classes="H2"
    )
    rt = build_cooperation_runtime_config(case, backend_id="orca", episode_seed=90304, cooperation_block=coop)
    engine = MuJoCoEngine(human_backend=create_human_backend("orca"))
    try:
        engine.load(rt)
        obs = engine.reset()
        # 1. Without sensor calibration -> explicit pending_sensor_calibration_09_06 (no fabricated zeros)
        gt_pending = extract_gt_tick(
            engine.get_ground_truth(),
            engine._loaded.collision,
            gt_config=gt_primitives_config,
            robot_radius_m=engine._loaded.world.scene.robot.radius_m,
            human_radius_m=rt.scenarios.human_profile.radius_m,
            actor_provenance=prov,
            backend_id="orca",
        )
        assert gt_pending["visibility"]["human_visibility_mask"] is None
        assert gt_pending["visibility"]["visibility_status"] == "pending_sensor_calibration_09_06"
        assert gt_pending["humans"]["human_valid_mask"][0]

        # 2. With 360-deg geometric LOS raycast at t=0: human is occluded by corner wall, yet valid=True!
        fov_cfg = {"max_range_m": 12.0, "hfov_rad": 2.0 * pi}
        gt_t0 = extract_gt_tick(
            engine.get_ground_truth(),
            engine._loaded.collision,
            gt_config=gt_primitives_config,
            robot_radius_m=engine._loaded.world.scene.robot.radius_m,
            human_radius_m=rt.scenarios.human_profile.radius_m,
            actor_provenance=prov,
            backend_id="orca",
            visibility_fov_config=fov_cfg,
        )
        assert bool(gt_t0["humans"]["human_valid_mask"][0]) is True
        assert bool(gt_t0["visibility"]["human_visibility_mask"][0]) is False
        assert gt_t0["visibility"]["visibility_reasons"][0] == "occluded_by_wall"

        # Drive robot forward toward corner until human emerges into LOS + FOV.
        became_visible_tick = None
        for tick in range(1, 120):
            step = engine.step(RobotAction("robot", Twist2D(0.40, 0.0, 0.0), obs.stamp.timestamp))
            obs = step.observation
            gt_k = extract_gt_tick(
                step.ground_truth,
                engine._loaded.collision,
                gt_config=gt_primitives_config,
                robot_radius_m=engine._loaded.world.scene.robot.radius_m,
                human_radius_m=rt.scenarios.human_profile.radius_m,
                step_result=step,
                actor_provenance=prov,
                backend_id="orca",
                visibility_fov_config=fov_cfg,
            )
            assert bool(gt_k["humans"]["human_valid_mask"][0]) is True
            if bool(gt_k["visibility"]["human_visibility_mask"][0]):
                became_visible_tick = tick
                break
        assert became_visible_tick is not None
        emit_gt_evidence(
            "t04_visibility_occluded_valid",
            {
                "t0_valid": True,
                "t0_visible": False,
                "t0_reason": gt_t0["visibility"]["visibility_reasons"][0],
                "became_visible_tick": became_visible_tick,
                "became_visible_time_s": became_visible_tick * 0.05,
                "uncalibrated_status": gt_pending["visibility"]["visibility_status"],
            },
        )
    finally:
        engine.close()


def test_t05_native_bev_walls_humans_and_anchor_lock(
    p1_catalog, cooperation_config, gt_primitives_config, emit_gt_evidence
):
    """T05: Native MuJoCo BEV rasterizes compiled walls + moving human and locks anchor frame."""
    case = _case(p1_catalog, "fa_head_on_w210")
    coop, _ = resolve_cooperation_settings(
        cooperation_config, case, backend_id="orca", episode_seed=90305, reaction_classes="H2"
    )
    rt = build_cooperation_runtime_config(case, backend_id="orca", episode_seed=90305, cooperation_block=coop)
    engine = MuJoCoEngine(human_backend=create_human_backend("orca"))
    try:
        engine.load(rt)
        obs = engine.reset()
        # Move robot and human closer so human sits well inside 6x6 m BEV window ([-3, +3] m around robot).
        for _ in range(55):
            step = engine.step(RobotAction("robot", Twist2D(0.45, 0.0, 0.0), obs.stamp.timestamp))
            obs = step.observation
        anchor_pose = step.ground_truth.robot.pose
        bev_anchor_t1 = rasterize_gt_bev(
            engine._loaded.collision,
            step.ground_truth,
            human_radius_m=rt.scenarios.human_profile.radius_m,
            bev_config=gt_primitives_config["bev"],
            anchor_pose=anchor_pose,
        )
        # Advance 10 more ticks and rasterize in the SAME locked anchor_pose!
        for _ in range(10):
            step2 = engine.step(RobotAction("robot", Twist2D(0.45, 0.0, 0.0), obs.stamp.timestamp))
            obs = step2.observation
        bev_anchor_t2 = rasterize_gt_bev(
            engine._loaded.collision,
            step2.ground_truth,
            human_radius_m=rt.scenarios.human_profile.radius_m,
            bev_config=gt_primitives_config["bev"],
            anchor_pose=anchor_pose,
        )
        assert bev_anchor_t1["gt_bev_occupancy"].shape == (120, 120)
        assert bev_anchor_t1["gt_bev_class_channels"].shape == (4, 120, 120)
        assert set(np.unique(bev_anchor_t1["gt_bev_occupancy"])).issuperset({0, 1, 3})
        # Static walls in the SAME locked anchor frame are bit-exact identical across time!
        np.testing.assert_array_equal(
            bev_anchor_t1["qa_bev_layers"]["static_total_occupancy"],
            bev_anchor_t2["qa_bev_layers"]["static_total_occupancy"],
        )
        # Human moved inside the locked anchor frame!
        dyn1 = bev_anchor_t1["qa_bev_layers"]["dynamic_human_occupancy"]
        dyn2 = bev_anchor_t2["qa_bev_layers"]["dynamic_human_occupancy"]
        assert int(dyn1.sum()) > 40 and int(dyn2.sum()) > 40
        assert not np.array_equal(dyn1, dyn2)

        # Rotate anchor by 45 deg and confirm static/dynamic remain populated & well-formed
        rotated_anchor = Pose2D(anchor_pose.x, anchor_pose.y, pi / 4.0)
        bev_rot45 = rasterize_gt_bev(
            engine._loaded.collision,
            step.ground_truth,
            human_radius_m=rt.scenarios.human_profile.radius_m,
            bev_config=gt_primitives_config["bev"],
            anchor_pose=rotated_anchor,
        )
        assert int(bev_rot45["qa_bev_layers"]["dynamic_human_occupancy"].sum()) > 40
        assert int(bev_rot45["qa_bev_layers"]["static_wall_occupancy"].sum()) > 200
        emit_gt_evidence(
            "t05_bev_raster",
            {
                "shape": list(bev_anchor_t1["gt_bev_occupancy"].shape),
                "resolution_m": gt_primitives_config["bev"]["resolution_m"],
                "encoding": gt_primitives_config["bev"]["encoding"],
                "class_names": list(bev_anchor_t1["metadata"]["class_names"]),
                "static_wall_cells_t1": int(bev_anchor_t1["qa_bev_layers"]["static_wall_occupancy"].sum()),
                "static_obstacle_cells_t1": int(bev_anchor_t1["qa_bev_layers"]["static_obstacle_occupancy"].sum()),
                "static_cells_t1": int(bev_anchor_t1["qa_bev_layers"]["static_total_occupancy"].sum()),
                "dynamic_cells_t1": int(dyn1.sum()),
                "dynamic_cells_t2": int(dyn2.sum()),
                "anchor_static_identical": True,
                "rot45_dynamic_cells": int(bev_rot45["qa_bev_layers"]["dynamic_human_occupancy"].sum()),
            },
        )
    finally:
        engine.close()

    # Verify static obstacle class (2) & SC contact on native arena_dataset with static_cylinder_b.
    arena_cfg = compose_config(
        overrides=[
            "worlds=arena_dataset",
            "scenarios=arena_dataset",
            "scenarios.robot.initial_pose=[-9.3,-2.2,0]",
        ]
    )
    arena_eng = MuJoCoEngine()
    try:
        arena_eng.load(arena_cfg)
        obs_a = arena_eng.reset()
        bev_arena = rasterize_gt_bev(
            arena_eng._loaded.collision,
            arena_eng.get_ground_truth(),
            human_radius_m=arena_cfg.scenarios.human_profile.radius_m,
            bev_config=gt_primitives_config["bev"],
        )
        assert bev_arena["gt_bev_occupancy"].shape == (120, 120)
        assert int((bev_arena["gt_bev_occupancy"] == 2).sum()) > 10
        assert int(bev_arena["qa_bev_layers"]["static_obstacle_occupancy"].sum()) > 10
        sc_gt = None
        for _ in range(65):
            st = arena_eng.step(RobotAction("robot", Twist2D(0.65, 0.0, 0.0), obs_a.stamp.timestamp))
            obs_a = st.observation
            gt_a = extract_gt_tick(
                st.ground_truth,
                arena_eng._loaded.collision,
                gt_config=gt_primitives_config,
                robot_radius_m=arena_eng._loaded.world.scene.robot.radius_m,
                human_radius_m=arena_cfg.scenarios.human_profile.radius_m,
                step_result=st,
            )
            if gt_a["gt_interaction_events"]["is_collision_static_obstacle"]:
                sc_gt = gt_a
                break
            if st.terminated or st.truncated:
                break
        assert sc_gt is not None
        assert sc_gt["gt_interaction_events"]["is_collision_static_obstacle"] is True
        assert sc_gt["gt_interaction_events"]["is_collision_wall"] is False
    finally:
        arena_eng.close()


def test_t06_substep_contact_between_control_ticks(
    p1_catalog_without_d_env, gt_primitives_config, emit_gt_evidence
):
    """T06: Substep wall contact inside a 50 ms tick is preserved with 2 ms timestamp and flags.

    Uses the 0.9 m FA world from the catalog without D-ENV (FA w090 has no witness)."""
    case = deepcopy(_case(p1_catalog_without_d_env, "fa_head_on_w090"))
    rt = OmegaConf.create(case["base_runtime_config"])
    engine = MuJoCoEngine()
    try:
        engine.load(rt)
        obs = engine.reset()
        contact_gt = None
        for _ in range(80):
            # Strafe directly into the north corridor wall (y=+0.45 m) to induce a real solver contact.
            step = engine.step(RobotAction("robot", Twist2D(0.0, 0.55, 0.0), obs.stamp.timestamp))
            obs = step.observation
            gt = extract_gt_tick(
                step.ground_truth,
                engine._loaded.collision,
                gt_config=gt_primitives_config,
                robot_radius_m=engine._loaded.world.scene.robot.radius_m,
                human_radius_m=rt.scenarios.human_profile.radius_m,
                step_result=step,
            )
            if gt["gt_interaction_events"]["is_collision_wall"]:
                contact_gt = gt
                break
            if step.terminated or step.truncated:
                break
        assert contact_gt is not None
        events = contact_gt["gt_interaction_events"]
        assert events["is_collision_wall"] is True
        assert events["is_collision_human"] is False
        assert len(events["substep_contacts"]) >= 1
        # Verify 2 ms substep contact timestamps fall strictly inside (start_ns, end_ns]
        end_ns = contact_gt["time_ns"]
        start_ns = end_ns - 50_000_000
        assert all(start_ns < c["time_ns"] <= end_ns and c["time_ns"] % 2_000_000 == 0 for c in events["substep_contacts"])
        emit_gt_evidence(
            "t06_substep_contacts",
            {
                "tick": contact_gt["tick"],
                "end_time_ns": end_ns,
                "is_collision_wall": events["is_collision_wall"],
                "has_transient_substep_contact": events["has_transient_substep_contact"],
                "first_contact": events["substep_contacts"][0],
                "substep_contact_count": len(events["substep_contacts"]),
            },
        )
    finally:
        engine.close()


def test_t07_native_feasibility_oracle_fixture(
    p1_catalog, cooperation_config, gt_primitives_config, emit_gt_evidence
):
    """T07: GT feasibility oracle classifies safe vs wall/human-colliding candidates on native state."""
    case = deepcopy(_case(p1_catalog, "fa_head_on_w120"))
    # Place human 0.85 m directly ahead of robot in the same lane so forward candidate collides.
    case["base_runtime_config"]["scenarios"]["robot"]["initial_pose"] = [0.0, 0.0, 0.0]
    case["base_runtime_config"]["scenarios"]["humans"][0]["initial_pose"] = [0.85, 0.0, -pi]
    coop, prov = resolve_cooperation_settings(
        cooperation_config, case, backend_id="orca", episode_seed=90307, reaction_classes="H3"
    )
    rt = build_cooperation_runtime_config(case, backend_id="orca", episode_seed=90307, cooperation_block=coop)
    engine = MuJoCoEngine(human_backend=create_human_backend("orca"))
    try:
        engine.load(rt)
        engine.reset()
        candidates = np.repeat(
            np.array(
                [
                    [0.0, 0.0, 0.0],    # hold -> safe
                    [-0.35, 0.0, 0.0],  # retreat along centerline -> safe
                    [0.55, 0.0, 0.0],   # advance into human -> human_collision
                    [0.0, 0.55, 0.0],   # strafe into north wall -> wall_collision
                ]
            )[:, None, :],
            10,
            axis=1,
        )
        gt = extract_gt_tick(
            engine.get_ground_truth(),
            engine._loaded.collision,
            gt_config=gt_primitives_config,
            robot_radius_m=engine._loaded.world.scene.robot.radius_m,
            human_radius_m=rt.scenarios.human_profile.radius_m,
            actor_provenance=prov,
            backend_id="orca",
            candidate_twists_body=candidates,
        )
        feas = gt["feasibility"]
        assert feas["action_feasibility_mask_gt"].tolist() == [True, True, False, False]
        assert feas["infeasible_reasons"] == (None, None, "human_collision", "wall_collision")
        assert feas["channel"] == "ground_truth_only"
        assert feas["inference_input"] is False
        emit_gt_evidence(
            "t07_feasibility_oracle",
            {
                "mask": feas["action_feasibility_mask_gt"].tolist(),
                "reasons": list(feas["infeasible_reasons"]),
                "min_wall_clearance_m": feas["candidate_min_wall_clearance_m"].tolist(),
                "min_human_clearance_m": feas["candidate_min_human_clearance_m"].tolist(),
            },
        )
    finally:
        engine.close()


def test_t08_no_gt_input_export_across_native_episode(
    p1_catalog, cooperation_config, gt_primitives_config, emit_gt_evidence
):
    """T08: Policy observation stream exports zero GT/BEV/feasibility/H1-H3 across a native rollout."""
    case = _case(p1_catalog, "fa_head_on_w210")
    coop, prov = resolve_cooperation_settings(
        cooperation_config, case, backend_id="orca", episode_seed=90308, reaction_classes="H1"
    )
    rt = build_cooperation_runtime_config(case, backend_id="orca", episode_seed=90308, cooperation_block=coop)
    engine = MuJoCoEngine(human_backend=create_human_backend("orca"))
    try:
        engine.load(rt)
        obs = engine.reset()
        checked_ticks = 0
        assert_policy_input_excludes_gt(obs)
        bundle0 = export_policy_observation_bundle(obs)
        assert_policy_input_excludes_gt(bundle0)
        checked_ticks += 1
        for _ in range(10):
            step = engine.step(RobotAction("robot", Twist2D(0.3, 0.0, 0.0), obs.stamp.timestamp))
            obs = step.observation
            assert_policy_input_excludes_gt(obs)
            bundle = export_policy_observation_bundle(obs)
            assert_policy_input_excludes_gt(bundle)
            checked_ticks += 1
        # Confirm GT record itself fails the policy-input guard (proving the guard is active!)
        gt_rec = extract_gt_tick(
            step.ground_truth,
            engine._loaded.collision,
            gt_config=gt_primitives_config,
            robot_radius_m=engine._loaded.world.scene.robot.radius_m,
            human_radius_m=rt.scenarios.human_profile.radius_m,
            step_result=step,
            actor_provenance=prov,
            backend_id="orca",
        )
        with pytest.raises(AssertionError):
            assert_policy_input_excludes_gt(gt_rec["bev"])
        with pytest.raises(AssertionError):
            assert_policy_input_excludes_gt(gt_rec["humans"]["human_model_policy"])
        emit_gt_evidence(
            "t08_no_gt_export",
            {"checked_policy_ticks": checked_ticks, "guard_rejects_gt_channels": True},
        )
    finally:
        engine.close()
