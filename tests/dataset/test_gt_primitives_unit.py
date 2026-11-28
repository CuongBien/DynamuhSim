"""Unit tests for TASK 09.03 GT primitives, BEV transforms, feasibility, and no-GT guard."""

from math import pi
from pathlib import Path

import numpy as np
import pytest

from narrow_nav.core.metadata import EpisodeConfig, EpisodeMetadata
from narrow_nav.core.observations import Observation, SensorSlot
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
from narrow_nav.simulation.world_geometry import Rectangle, WorldCollision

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


def test_bev_wall_human_and_anchor_rotation_invariance():
    cfg = load_gt_primitives_config(GT_YAML)
    collision = _corridor_collision()
    stamp = _meta().stamp(0)

    # Place robot at origin facing +X, human 1.5 m directly ahead.
    truth_0 = GroundTruthState(
        stamp,
        RobotState("robot", Pose2D(0.0, 0.0, 0.0), Twist2D(0.0, 0.0, 0.0), stamp.timestamp),
        (HumanState("human_01", Pose2D(1.5, 0.0, -pi), Velocity2D(-0.8, 0.0), Point2D(-3.0, 0.0), stamp.timestamp),),
    )
    bev_0 = rasterize_gt_bev(collision, truth_0, human_radius_m=0.25, bev_config=cfg["bev"])
    grid_0 = bev_0["gt_bev_occupancy"]
    layers_0 = bev_0["qa_bev_layers"]

    assert grid_0.shape == (80, 80)
    assert grid_0.dtype == np.uint8
    assert set(np.unique(grid_0)).issubset({0, 1})
    np.testing.assert_array_equal(
        grid_0, (layers_0["static_total_occupancy"] | layers_0["dynamic_human_occupancy"]).astype(np.uint8)
    )
    # Human at (+1.5, 0.0) in local robot frame -> ix = round((1.5 - (-3.0))/0.075 - 0.5) = 60, iy = 40
    assert layers_0["dynamic_human_occupancy"][60, 40]
    assert not layers_0["static_total_occupancy"][60, 40]
    # North wall at y=+1.1 -> iy = int((1.1 + 3.0)/0.075) = 54 -> static wall occupied
    assert layers_0["static_wall_occupancy"][40, 55]
    assert not layers_0["dynamic_human_occupancy"][40, 55]

    # Rotate anchor by +90 deg (robot facing +Y): the same world human at (+1.5, 0.0)
    # now sits to the robot's RIGHT (local x=0, y=-1.5 -> ix=40, iy=20).
    bev_rot = rasterize_gt_bev(
        collision,
        truth_0,
        human_radius_m=0.25,
        bev_config=cfg["bev"],
        anchor_pose=Pose2D(0.0, 0.0, pi / 2.0),
    )
    dyn_rot = bev_rot["qa_bev_layers"]["dynamic_human_occupancy"]
    assert dyn_rot[40, 20]
    assert not dyn_rot[60, 40]
    # Exact 90-degree symmetry: rotating world frame by +pi/2 maps (ix, iy) -> (79-iy, ix) approximately
    assert abs(int(dyn_rot.sum()) - int(layers_0["dynamic_human_occupancy"].sum())) <= 2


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
    assert gt["gt_interaction_events"]["is_deadlock"] is None
    assert gt["gt_interaction_events"]["deadlock_status"] == "deferred_to_task_09_10"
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
