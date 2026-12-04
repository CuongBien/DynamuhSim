"""M1 ``predicted_human_traj`` supervision target (P3.out.01), researcher decision D09.

Approved convention (2026-12-04):

* ``Dh = 4``: every future step carries ``(dx_m, dy_m, vx_mps, vy_mps)``.
* ``(dx, dy)`` is cumulative from the anchor: ``p(t_k + k*dt) - p(t_k)``, where
  ``p(t_k)`` is the same human's position at the anchor time ``t_k``.
* ``(vx, vy)`` is the human's ground-truth world velocity at ``t_k + k*dt``.
* Both are expressed in ``anchor_robot_base``: the robot base frame frozen at
  ``t_k``. The frame does not follow the robot during the future window, so the
  target describes the human's own motion, not motion relative to the moving robot.

The model observes ``[t_k - 2 s, t_k]`` and predicts ``k = 1 .. 30`` (``dt = 0.1 s``).
History is model input only and never part of this target.

This module is pure NumPy and belongs to the ground-truth / supervision channel. Its
output must never be exported as robot policy or World Model inference input.
"""

from __future__ import annotations

from collections.abc import Sequence
from math import cos, sin
from typing import Any

import numpy as np

M1_TARGET_ID = "m1_cumulative_delta_vel_v1"
M1_TARGET_DH = 4
M1_TARGET_COLUMNS = ("dx_m", "dy_m", "vx_mps", "vy_mps")
M1_TARGET_FRAME = "anchor_robot_base"
M1_POSITION_MODE = "cumulative_from_anchor"
M1_POSITION_ORIGIN = "human_position_at_anchor"
M1_VELOCITY_SOURCE = "gt_human_world_velocity"
M1_TARGET_SPEC: dict[str, Any] = {
    "target_id": M1_TARGET_ID,
    "dh": M1_TARGET_DH,
    "columns": list(M1_TARGET_COLUMNS),
    "frame_mode": M1_TARGET_FRAME,
    "position_mode": M1_POSITION_MODE,
    "position_origin": M1_POSITION_ORIGIN,
    "velocity_source": M1_VELOCITY_SOURCE,
}


def validate_m1_target_config(
    cfg: dict[str, Any],
    *,
    expected_horizon_steps: int | None = None,
    expected_dt_s: float | None = None,
) -> None:
    """Reject any ``m1_target`` block that drifts from the approved D09 convention."""
    for key, expected in M1_TARGET_SPEC.items():
        value = cfg.get(key)
        if key == "columns":
            value = list(value) if value is not None else None
        if value != expected:
            raise ValueError(
                f"m1_target.{key}={value!r} differs from approved D09 value {expected!r}"
            )
    if expected_horizon_steps is not None and int(cfg["horizon_steps"]) != int(
        expected_horizon_steps
    ):
        raise ValueError(
            f"m1_target.horizon_steps={cfg['horizon_steps']} != {expected_horizon_steps}"
        )
    if (
        expected_dt_s is not None
        and abs(float(cfg["horizon_dt_s"]) - expected_dt_s) > 1e-9
    ):
        raise ValueError(
            f"m1_target.horizon_dt_s={cfg['horizon_dt_s']} != {expected_dt_s}"
        )


def _world_to_anchor_rotation(anchor_yaw_rad: float) -> np.ndarray:
    c, s = cos(anchor_yaw_rad), sin(anchor_yaw_rad)
    # Rows map a world-frame vector into the anchor robot base frame: R(yaw)^T.
    return np.array([[c, s], [-s, c]], dtype=np.float64)


def build_m1_human_trajectory_target(
    *,
    anchor_robot_pose_world: Sequence[float],
    anchor_human_states_world: np.ndarray,
    anchor_human_valid_mask: np.ndarray,
    future_human_states_world: np.ndarray,
    future_human_valid_mask: np.ndarray,
    valid_horizon_mask: np.ndarray,
    human_actor_ids: Sequence[str | None],
) -> dict[str, Any]:
    """Build the D09 M1 target ``(H, N, 4)`` with its validity mask.

    Args:
        anchor_robot_pose_world: Robot ``(x, y, yaw)`` in ``world`` at the anchor.
        anchor_human_states_world: ``(N, 4)`` human ``(x, y, vx, vy)`` in ``world``
            at the anchor, same actor order as ``human_actor_ids``.
        anchor_human_valid_mask: ``(N,)`` humans present at the anchor.
        future_human_states_world: ``(H, N, 4)`` human ``(x, y, vx, vy)`` in
            ``world`` at ``t_k + k*dt`` for ``k = 1 .. H``.
        future_human_valid_mask: ``(H, N)`` humans present at each future step.
        valid_horizon_mask: ``(H,)`` steps before the terminal event.
        human_actor_ids: Stable padded roster, length ``N``.

    A cell is valid only when the human exists at the anchor (the origin of the
    cumulative delta), exists at step ``k`` and step ``k`` precedes the terminal
    event. Invalid cells are NaN; nothing is extrapolated past the terminal event.
    """
    anchor_pose = np.asarray(anchor_robot_pose_world, dtype=np.float64)
    anchor_states = np.asarray(anchor_human_states_world, dtype=np.float64)
    anchor_valid = np.asarray(anchor_human_valid_mask, dtype=bool)
    future_states = np.asarray(future_human_states_world, dtype=np.float64)
    future_valid = np.asarray(future_human_valid_mask, dtype=bool)
    horizon_valid = np.asarray(valid_horizon_mask, dtype=bool)

    if anchor_pose.shape != (3,) or not np.all(np.isfinite(anchor_pose)):
        raise ValueError("anchor_robot_pose_world must be a finite (x, y, yaw)")
    if future_states.ndim != 3 or future_states.shape[2] != 4:
        raise ValueError("future_human_states_world must have shape (H, N, 4)")
    horizon, n_max, _ = future_states.shape
    if anchor_states.shape != (n_max, 4) or anchor_valid.shape != (n_max,):
        raise ValueError("anchor human arrays must have shapes (N, 4) and (N,)")
    if future_valid.shape != (horizon, n_max) or horizon_valid.shape != (horizon,):
        raise ValueError("masks must have shapes (H, N) and (H,)")
    if len(human_actor_ids) != n_max:
        raise ValueError("human_actor_ids must list one entry per roster slot")
    if np.any(anchor_valid & ~np.all(np.isfinite(anchor_states), axis=1)):
        raise ValueError("valid anchor human states must be finite")

    mask = future_valid & horizon_valid[:, None] & anchor_valid[None, :]
    if np.any(mask & ~np.all(np.isfinite(future_states), axis=2)):
        raise ValueError("valid future human states must be finite")

    rotation = _world_to_anchor_rotation(float(anchor_pose[2]))
    delta_world = future_states[:, :, 0:2] - anchor_states[None, :, 0:2]
    values = np.full((horizon, n_max, M1_TARGET_DH), np.nan, dtype=np.float64)
    values[..., 0:2] = delta_world @ rotation.T
    values[..., 2:4] = future_states[:, :, 2:4] @ rotation.T
    values[~mask] = np.nan

    return {
        **M1_TARGET_SPEC,
        "columns": M1_TARGET_COLUMNS,
        "horizon_steps": int(horizon),
        "values": values,
        "mask": mask,
        "human_actor_ids": tuple(human_actor_ids),
        "anchor_robot_pose_world": anchor_pose.copy(),
        "channel": "ground_truth_only",
        "inference_feature": False,
    }


def m1_trajectory_positions(target: dict[str, Any]) -> np.ndarray:
    """Return the predicted positions ``(H, N, 2)`` relative to each human at the anchor.

    With the cumulative convention this is just the ``(dx, dy)`` columns, so ADE/FDE
    are computed directly without integrating per-step displacements.
    """
    return np.asarray(target["values"], dtype=np.float64)[..., 0:2]
