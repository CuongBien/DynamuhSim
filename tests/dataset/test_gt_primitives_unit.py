"""Unit tests for TASK 09.03 GT primitives, BEV transforms, feasibility, and no-GT guard."""

from math import pi
from pathlib import Path

import numpy as np
import pytest

from narrow_nav.core.actions import MotionBatch, RobotAction
from narrow_nav.core.metadata import EpisodeConfig, EpisodeMetadata
from narrow_nav.core.observations import Observation, SensorSlot
from narrow_nav.core.protocols import ContactEvent, SimulationStepResult
from narrow_nav.core.states import GroundTruthState, HumanState, RobotState
from narrow_nav.core.types import Point2D, Pose2D, Twist2D, Velocity2D
from narrow_nav.dataset.ground_truth import (
    assert_policy_input_excludes_gt,
    compute_action_feasibility_mask_gt,
    compute_geometric_visibility_mask,
    export_policy_observation_bundle,
    extract_gt_tick,
    load_gt_primitives_config,
    rasterize_gt_bev,
)
from narrow_nav.simulation.world_geometry import Circle, Rectangle, WorldCollision

ROOT = Path(__file__).resolve().parents[2]
GT_YAML = ROOT / "configs/dataset/gt_primitives_v1.yaml"


def _meta():
    return EpisodeMetadata(
        run_id="gt_unit",
        episode_ordinal=0,
        config=EpisodeConfig("s", 7, 50_000_000, 2_000_000, 1_000_000_000),
        config_sha256="a" * 64,
        git_commit="b" * 40,
        git_dirty=False,
    )


def _corridor_collision():
    floor = Rectangle(-5.0, 5.0, -1.0, 1.0)
    north = Rectangle(-5.0, 5.0, 1.0, 1.2)
    south = Rectangle(-5.0, 5.0, -1.2, -1.0)
    return WorldCollision((floor,), (north, south), ("wall_n", "wall_s"))


def _corridor_with_static_obstacles():
    floor = Rectangle(-5.0, 5.0, -1.0, 1.0)
    north = Rectangle(-5.0, 5.0, 1.0, 1.2)
    south = Rectangle(-5.0, 5.0, -1.2, -1.0)
    pillar = Circle(0.0, -0.55, 0.15)
    bin_box = Rectangle(-1.5, -1.1, 0.2, 0.6)
    return WorldCollision(
        (floor,),
        (north, south, pillar, bin_box),
        ("wall_n", "wall_s", "static_cylinder_a", "trash_bin_01"),
    )


def test_bev_wall_static_obstacle_human_and_anchor_rotation_invariance():
    cfg = load_gt_primitives_config(GT_YAML)
    assert cfg["bev"]["resolution_m"] == pytest.approx(0.05)
    assert (cfg["bev"]["grid_height"], cfg["bev"]["grid_width"]) == (120, 120)
    assert cfg["bev"]["encoding"] == "multiclass_uint8"

    collision = _corridor_with_static_obstacles()
    stamp = _meta().stamp(0)

    # Place robot at origin facing +X, human 1.5 m directly ahead.
    truth_0 = GroundTruthState(
        stamp,
        RobotState("robot", Pose2D(0.0, 0.0, 0.0), Twist2D(0.0, 0.0, 0.0), stamp.timestamp),
        (HumanState("human_01", Pose2D(1.5, 0.0, -pi), Velocity2D(-0.8, 0.0), Point2D(-3.0, 0.0), stamp.timestamp),),
    )
    bev_0 = rasterize_gt_bev(collision, truth_0, human_radius_m=0.25, bev_config=cfg["bev"])
    grid_0 = bev_0["gt_bev_occupancy"]
    ch_0 = bev_0["gt_bev_class_channels"]
    layers_0 = bev_0["qa_bev_layers"]

    assert grid_0.shape == (120, 120)
    assert grid_0.dtype == np.uint8
    assert ch_0.shape == (4, 120, 120)
    assert ch_0.dtype == np.uint8
    assert bev_0["metadata"]["class_names"] == ["free", "wall", "static_obstacle", "human"]
    assert set(np.unique(grid_0)) == {0, 1, 2, 3}
    # Channels are mutually exclusive and partition the full 120x120 grid.
    assert np.all(ch_0.sum(axis=0) == 1)
    np.testing.assert_array_equal(
        layers_0["binary_occupancy"],
        (layers_0["static_total_occupancy"] | layers_0["dynamic_human_occupancy"]).astype(np.uint8),
    )
    # Human at (+1.5, 0.0) -> ix = int((1.5 + 3.0) / 0.05) = 90, iy = 60 -> class 3
    assert grid_0[90, 60] == 3
    assert layers_0["dynamic_human_occupancy"][90, 60]
    assert not layers_0["static_total_occupancy"][90, 60]
    # Static obstacle Circle(0.0, -0.55, 0.15) -> ix = 60, iy = int((-0.55 + 3.0) / 0.05) = 49 -> class 2
    assert grid_0[60, 49] == 2
    assert layers_0["static_obstacle_occupancy"][60, 49]
    assert not layers_0["static_wall_occupancy"][60, 49]
    # Named box obstacle trash_bin_01 at (-1.3, +0.4) -> ix = 34, iy = 68 -> class 2
    assert grid_0[34, 68] == 2
    assert layers_0["static_obstacle_occupancy"][34, 68]
    # North wall at y=+1.1 -> ix = 60, iy = int((1.1 + 3.0) / 0.05) = 82 -> class 1
    assert grid_0[60, 82] == 1
    assert layers_0["static_wall_occupancy"][60, 82]
    assert not layers_0["dynamic_human_occupancy"][60, 82]

    # Rotate anchor by +90 deg (robot facing +Y): the same world human at (+1.5, 0.0)
    # now sits to the robot's RIGHT (local x=0, y=-1.5 -> ix=60, iy=30).
    bev_rot = rasterize_gt_bev(
        collision,
        truth_0,
        human_radius_m=0.25,
        bev_config=cfg["bev"],
        anchor_pose=Pose2D(0.0, 0.0, pi / 2.0),
    )
    dyn_rot = bev_rot["qa_bev_layers"]["dynamic_human_occupancy"]
    assert bev_rot["gt_bev_occupancy"][60, 30] == 3
    assert dyn_rot[60, 30]
    assert not dyn_rot[90, 60]
    assert abs(int(dyn_rot.sum()) - int(layers_0["dynamic_human_occupancy"].sum())) <= 2


def test_extract_gt_tick_splits_wall_vs_static_obstacle_contacts():
    cfg = load_gt_primitives_config(GT_YAML)
    collision = _corridor_with_static_obstacles()
    stamp0 = _meta().stamp(0)
    stamp1 = _meta().stamp(1)
    truth = GroundTruthState(
        stamp1,
        RobotState("robot", Pose2D(0.0, 0.0, 0.0), Twist2D(0.0, 0.0, 0.0), stamp1.timestamp),
        (),
    )
    obs = Observation(stamp1, (SensorSlot("depth", "missing", reason="not_configured"),))
    batch = MotionBatch(stamp0, RobotAction("robot", Twist2D(0.0, 0.0, 0.0), stamp0.timestamp), ())
    step_sc = SimulationStepResult(
        batch,
        batch,
        batch,
        obs,
        truth,
        contacts=(ContactEvent(stamp1.timestamp.time_ns, "robot", "static_cylinder_a", "robot_wall"),),
    )
    gt_sc = extract_gt_tick(
        truth,
        collision,
        gt_config=cfg,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        step_result=step_sc,
    )
    assert gt_sc["gt_interaction_events"]["is_collision_static_obstacle"] is True
    assert gt_sc["gt_interaction_events"]["is_collision_wall"] is False
    assert gt_sc["gt_interaction_events"]["is_collision_human"] is False

    step_wc = SimulationStepResult(
        batch,
        batch,
        batch,
        obs,
        truth,
        contacts=(ContactEvent(stamp1.timestamp.time_ns, "robot", "wall_n", "robot_wall"),),
    )
    gt_wc = extract_gt_tick(
        truth,
        collision,
        gt_config=cfg,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        step_result=step_wc,
    )
    assert gt_wc["gt_interaction_events"]["is_collision_wall"] is True
    assert gt_wc["gt_interaction_events"]["is_collision_static_obstacle"] is False


def test_feasibility_oracle_distinguishes_safe_wall_and_human_candidates():
    collision = _corridor_collision()
    stamp = _meta().stamp(0)
    truth = GroundTruthState(
        stamp,
        RobotState("robot", Pose2D(0.0, 0.0, 0.0), Twist2D(0.0, 0.0, 0.0), stamp.timestamp),
        (HumanState("human_01", Pose2D(0.75, 0.0, -pi), Velocity2D(0.0, 0.0), Point2D(-2.0, 0.0), stamp.timestamp),),
    )
    candidates = [
        [0.0, 0.0, 0.0],    # 0: stay still -> feasible
        [-0.4, 0.0, 0.0],   # 1: move away from human in clear corridor -> feasible
        [0.6, 0.0, 0.0],    # 2: drive straight into human at x=0.75 over 1.0 s -> human_collision
        [0.0, 0.9, 0.0],    # 3: strafe straight into north wall at y=1.0 -> wall_collision
    ]
    # 10 steps * 0.1 s = 1.0 s horizon
    seqs = np.repeat(np.asarray(candidates)[:, None, :], 10, axis=1)
    res = compute_action_feasibility_mask_gt(
        collision, truth, seqs, robot_radius_m=0.18, human_radius_m=0.25, horizon_dt_s=0.1, planning_margin_m=0.05
    )
    assert res["channel"] == "ground_truth_only"
    assert res["inference_input"] is False
    assert res["action_feasibility_mask_gt"].tolist() == [True, True, False, False]
    assert res["infeasible_reasons"] == (None, None, "human_collision", "wall_collision")


def test_padding_pending_statuses_and_no_gt_export_guard():
    cfg = load_gt_primitives_config(GT_YAML)
    collision = _corridor_collision()
    stamp = _meta().stamp(0)
    truth = GroundTruthState(
        stamp,
        RobotState("robot", Pose2D(0.0, 0.0, 0.0), Twist2D(0.0, 0.0, 0.0), stamp.timestamp),
        (HumanState("human_01", Pose2D(1.5, 0.0, -pi), Velocity2D(0.0, 0.0), Point2D(-2.0, 0.0), stamp.timestamp),),
    )
    gt = extract_gt_tick(
        truth,
        collision,
        gt_config=cfg,
        robot_radius_m=0.18,
        human_radius_m=0.25,
        backend_id="sfm_jupedsim",
        n_max=6,
    )
    assert gt["humans"]["human_valid_mask"].tolist() == [True, False, False, False, False, False]
    assert gt["humans"]["human_actor_ids"] == ("human_01", None, None, None, None, None)
    assert gt["humans"]["human_desired_motion"]["status"] == "unavailable"
    assert gt["visibility"]["human_visibility_mask"] is None
    assert gt["visibility"]["visibility_status"] == "pending_sensor_calibration_09_06"
    assert "is_deadlock" not in gt["gt_interaction_events"]
    assert "deadlock_status" not in gt["gt_interaction_events"]
    assert "deadlock_type" not in gt["gt_interaction_events"]
    assert gt["sensor_clean_reference"]["lidar"]["status"] == "not_configured_in_profile"
    assert gt["sensor_clean_reference"]["imu"]["status"] == "not_configured_in_profile"
    assert gt["sensor_clean_reference"]["encoder"]["status"] == "not_configured_in_profile"
    assert gt["sensor_clean_reference"]["odometry"]["status"] == "not_configured_in_profile"
    assert gt["future_tensors"]["status"] == "offline_constructed_in_task_09_12"

    # Geometric visibility distinguishes behind-robot outside FOV from valid existence
    vis = compute_geometric_visibility_mask(
        collision, truth, n_max=6, max_range_m=6.0, hfov_rad=pi / 2.0
    )
    assert vis["human_visibility_mask"][0]
    assert not vis["human_visibility_mask"][1]

    # Observation bundle passes no-GT check; injecting any GT key fails immediately
    obs = Observation(stamp, (SensorSlot("depth", "missing", reason="not_configured"),))
    bundle = export_policy_observation_bundle(obs)
    assert_policy_input_excludes_gt(bundle)
    with pytest.raises(AssertionError, match="gt_bev_occupancy"):
        assert_policy_input_excludes_gt({**bundle, "gt_bev_occupancy": [[0]]})
    with pytest.raises(AssertionError, match="action_feasibility_mask_gt"):
        assert_policy_input_excludes_gt({"nested": {"action_feasibility_mask_gt": [True]}})
    with pytest.raises(AssertionError, match="reaction_class_gt"):
        assert_policy_input_excludes_gt({"actors": [{"reaction_class_gt": "H1"}]})
