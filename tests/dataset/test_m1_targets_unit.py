"""Unit tests for the D09 M1 target: Dh=4, cumulative from anchor, anchor_robot_base."""

from math import pi
from pathlib import Path

import numpy as np
import pytest

from narrow_nav.dataset.ground_truth import load_gt_primitives_config
from narrow_nav.dataset.m1_targets import (
    M1_TARGET_COLUMNS,
    M1_TARGET_DH,
    build_m1_human_trajectory_target,
    m1_trajectory_positions,
    validate_m1_target_config,
)

REPO = Path(__file__).resolve().parents[2]
H = 30
DT = 0.1
IDS = ("human_01", "human_02", None)


N_SLOTS = len(IDS)


def _walk(start_xy, vel_xy, n=N_SLOTS):
    """Constant-velocity walk for human slot 0; other slots copy it with an offset."""
    anchor = np.full((n, 4), np.nan)
    future = np.full((H, n, 4), np.nan)
    for slot in range(n - 1):
        x0 = np.asarray(start_xy, dtype=float) + [0.0, slot]
        anchor[slot] = [*x0, *vel_xy]
        for k in range(1, H + 1):
            future[k - 1, slot] = [*(x0 + np.asarray(vel_xy) * k * DT), *vel_xy]
    valid = np.zeros((H, n), dtype=bool)
    valid[:, : n - 1] = True
    return anchor, valid[0].copy(), future, valid


def _target(robot_pose, anchor, anchor_valid, future, future_valid, horizon=None):
    return build_m1_human_trajectory_target(
        anchor_robot_pose_world=robot_pose,
        anchor_human_states_world=anchor,
        anchor_human_valid_mask=anchor_valid,
        future_human_states_world=future,
        future_human_valid_mask=future_valid,
        valid_horizon_mask=np.ones(H, dtype=bool) if horizon is None else horizon,
        human_actor_ids=IDS,
    )


def test_shape_columns_and_cumulative_delta_for_head_on_walk():
    target = _target((0.0, 0.0, 0.0), *_walk((3.0, 0.0), (-1.0, 0.0)))
    values = target["values"]
    assert M1_TARGET_DH == 4
    assert values.shape == (H, len(IDS), 4)
    assert (
        target["columns"] == M1_TARGET_COLUMNS == ("dx_m", "dy_m", "vx_mps", "vy_mps")
    )
    assert target["frame_mode"] == "anchor_robot_base"
    assert target["position_mode"] == "cumulative_from_anchor"
    steps = np.arange(1, H + 1)
    np.testing.assert_allclose(values[:, 0, 0], -DT * steps)
    np.testing.assert_allclose(values[:, 0, 1], 0.0, atol=1e-12)
    np.testing.assert_allclose(values[:, 0, 2:4], [[-1.0, 0.0]] * H)
    np.testing.assert_allclose(values[-1, 0, 0:2], [-3.0, 0.0])


def test_frame_is_rotated_to_anchor_robot_heading_and_ignores_robot_translation():
    walk = _walk((0.0, 2.0), (0.0, 1.0))
    facing_left = _target((5.0, -7.0, pi / 2), *walk)["values"]
    # World +y is the robot's forward axis when the robot faces +y at the anchor.
    np.testing.assert_allclose(facing_left[:, 0, 0], DT * np.arange(1, H + 1))
    np.testing.assert_allclose(facing_left[:, 0, 1], 0.0, atol=1e-12)
    np.testing.assert_allclose(facing_left[:, 0, 2:4], [[1.0, 0.0]] * H, atol=1e-12)
    at_origin = _target((0.0, 0.0, pi / 2), *walk)["values"]
    np.testing.assert_allclose(facing_left, at_origin)


def test_cumulative_equals_sum_of_per_step_increments():
    anchor, anchor_valid, future, valid = _walk((1.0, 1.0), (0.4, -0.3))
    future[:, 0, 0:2] += np.random.default_rng(3).normal(scale=0.02, size=(H, 2))
    target = _target((0.2, 0.1, 0.7), anchor, anchor_valid, future, valid)
    cumulative = m1_trajectory_positions(target)[:, 0]
    increments = np.diff(np.vstack([np.zeros(2), cumulative]), axis=0)
    np.testing.assert_allclose(np.cumsum(increments, axis=0), cumulative)
    assert np.linalg.norm(cumulative[0]) < 0.2


def test_terminal_padding_and_absent_humans_are_masked_nan():
    anchor, anchor_valid, future, valid = _walk((2.0, 0.0), (-1.0, 0.0))
    horizon = np.zeros(H, dtype=bool)
    horizon[:12] = True
    future[12:] = np.nan
    valid[12:] = False
    anchor_valid[1] = False
    anchor[1] = np.nan
    target = _target((0.0, 0.0, 0.0), anchor, anchor_valid, future, valid, horizon)
    mask, values = target["mask"], target["values"]
    assert mask[:12, 0].all() and not mask[12:, 0].any()
    assert not mask[:, 1].any() and not mask[:, 2].any()
    assert np.isnan(values[~mask]).all()
    assert np.isfinite(values[mask]).all()
    assert target["channel"] == "ground_truth_only"
    assert target["inference_feature"] is False


def test_rejects_bad_shapes_and_non_finite_valid_inputs():
    anchor, anchor_valid, future, valid = _walk((2.0, 0.0), (-1.0, 0.0))
    with pytest.raises(ValueError, match="H, N, 4"):
        _target((0, 0, 0), anchor, anchor_valid, future[..., :2], valid)
    with pytest.raises(ValueError, match="finite"):
        _target((0, 0, np.nan), anchor, anchor_valid, future, valid)
    broken = future.copy()
    broken[3, 0, 0] = np.nan
    with pytest.raises(ValueError, match="future human states must be finite"):
        _target((0, 0, 0), anchor, anchor_valid, broken, valid)


def test_repo_config_carries_approved_d09_block():
    cfg = load_gt_primitives_config(REPO / "configs/dataset/gt_primitives_v1.yaml")
    validate_m1_target_config(
        cfg["m1_target"], expected_horizon_steps=30, expected_dt_s=0.1
    )


@pytest.mark.parametrize(
    ("key", "value"),
    [
        ("dh", 2),
        ("position_mode", "per_step_delta"),
        ("frame_mode", "robot_base"),
        ("columns", ["dx_m", "dy_m"]),
    ],
)
def test_config_rejects_drift_from_d09(key, value):
    cfg = load_gt_primitives_config(REPO / "configs/dataset/gt_primitives_v1.yaml")
    drifted = {**cfg["m1_target"], key: value}
    with pytest.raises(ValueError, match="D09"):
        validate_m1_target_config(drifted)


def test_config_rejects_horizon_mismatch():
    cfg = load_gt_primitives_config(REPO / "configs/dataset/gt_primitives_v1.yaml")
    with pytest.raises(ValueError, match="horizon_steps"):
        validate_m1_target_config(cfg["m1_target"], expected_horizon_steps=20)
