"""Dataset-layer proprioception feature builder (D=6/D=16) and QA ATE/RPE metrics.

Raw proprioception streams (`imu`, `wheel_encoder`, `odometry`) remain untouched
in `Observation`. This module provides:
1. Optional downstream model feature construction strictly from onboard
   `SensorObservation` payloads (`D=6` or `D=16`; final choice deferred to
   TASK 09.12/09.13).
2. Offline QA ATE/RPE comparison between dead-reckoning odometry and
   odom-epoch ground-truth references (`CleanOdometryReference`).
"""

from __future__ import annotations

from math import cos, sin
from typing import Any, Literal

import numpy as np

from narrow_nav.core.geometry import wrap_yaw
from narrow_nav.core.observations import SensorObservation
from narrow_nav.simulation.proprioception_config import (
    IMU_SENSOR_ID,
    ODOMETRY_SENSOR_ID,
    WHEEL_ENCODER_SENSOR_ID,
    parse_odometry_payload,
)

PROPRIO_D6_COLUMNS = (
    "dx_body_m",
    "dy_body_m",
    "dyaw_rad",
    "vx_est_mps",
    "vy_est_mps",
    "omega_est_radps",
)

PROPRIO_D16_COLUMNS = PROPRIO_D6_COLUMNS + (
    "imu_ax_mps2",
    "imu_ay_mps2",
    "imu_az_mps2",
    "imu_gx_radps",
    "imu_gy_radps",
    "imu_gz_radps",
    "wheel_fl_radps",
    "wheel_fr_radps",
    "wheel_rl_radps",
    "wheel_rr_radps",
)


def build_proprioception_feature(
    curr_odom: SensorObservation,
    prev_odom: SensorObservation | None = None,
    *,
    imu_sample: SensorObservation | None = None,
    encoder_sample: SensorObservation | None = None,
    dim: Literal[6, 16] = 6,
) -> dict[str, Any]:
    """Construct optional D=6 or D=16 proprioception feature strictly from Observation.

    Raw streams are preserved independently; ground-truth poses or clean sensor
    references are never accepted here.
    """
    if not isinstance(curr_odom, SensorObservation) or (
        curr_odom.sensor_id != ODOMETRY_SENSOR_ID
    ):
        raise TypeError("curr_odom must be a SensorObservation with sensor_id='odometry'")
    if curr_odom.payload is None:
        raise ValueError("curr_odom payload is missing")
    curr = parse_odometry_payload(curr_odom.payload)
    pose_curr = curr["pose_est_odom"]
    twist_curr = curr["twist_est_base"]

    if prev_odom is None:
        dx_b, dy_b, dyaw = 0.0, 0.0, 0.0
    else:
        if not isinstance(prev_odom, SensorObservation) or (
            prev_odom.sensor_id != ODOMETRY_SENSOR_ID
        ):
            raise TypeError(
                "prev_odom must be a SensorObservation with sensor_id='odometry'"
            )
        if prev_odom.payload is None:
            raise ValueError("prev_odom payload is missing")
        prev = parse_odometry_payload(prev_odom.payload)
        pose_prev = prev["pose_est_odom"]
        dx_o = float(pose_curr[0] - pose_prev[0])
        dy_o = float(pose_curr[1] - pose_prev[1])
        c, s = cos(float(pose_prev[2])), sin(float(pose_prev[2]))
        dx_b = c * dx_o + s * dy_o
        dy_b = -s * dx_o + c * dy_o
        dyaw = wrap_yaw(float(pose_curr[2] - pose_prev[2]))

    d6 = np.array(
        [
            dx_b,
            dy_b,
            dyaw,
            float(twist_curr[0]),
            float(twist_curr[1]),
            float(twist_curr[2]),
        ],
        dtype=np.float64,
    )

    if dim == 6:
        return {
            "vector": d6,
            "dim": 6,
            "columns": PROPRIO_D6_COLUMNS,
            "capture_time_ns": curr_odom.capture_time_ns,
            "available_time_ns": curr_odom.available_time_ns,
            "channel": "observation_only",
            "raw_streams_preserved": True,
            "provisional_decision": "final_dim_deferred_to_task_09_12_or_09_13",
        }
    if dim != 16:
        raise ValueError(f"unsupported proprioception feature dim={dim}; expected 6 or 16")

    if (
        not isinstance(imu_sample, SensorObservation)
        or imu_sample.sensor_id != IMU_SENSOR_ID
        or imu_sample.payload is None
        or imu_sample.payload.shape != (6,)
    ):
        raise ValueError("dim=16 requires a valid 6-axis IMU SensorObservation")
    if (
        not isinstance(encoder_sample, SensorObservation)
        or encoder_sample.sensor_id != WHEEL_ENCODER_SENSOR_ID
        or encoder_sample.payload is None
        or encoder_sample.payload.shape != (4,)
    ):
        raise ValueError(
            "dim=16 requires a valid 4-wheel wheel_encoder SensorObservation"
        )

    imu_arr = np.asarray(imu_sample.payload.values, dtype=np.float64)
    enc_arr = np.asarray(encoder_sample.payload.values, dtype=np.float64)
    d16 = np.concatenate((d6, imu_arr, enc_arr))
    return {
        "vector": d16,
        "dim": 16,
        "columns": PROPRIO_D16_COLUMNS,
        "capture_time_ns": curr_odom.capture_time_ns,
        "available_time_ns": max(
            curr_odom.available_time_ns,
            imu_sample.available_time_ns,
            encoder_sample.available_time_ns,
        ),
        "channel": "observation_only",
        "raw_streams_preserved": True,
        "provisional_decision": "final_dim_deferred_to_task_09_12_or_09_13",
    }


def _relative_se2(p0: np.ndarray, p1: np.ndarray) -> tuple[float, float, float]:
    """Compute SE(2) relative transform T(p0)^(-1) * T(p1) -> (dx, dy, dyaw)."""
    dx = float(p1[0] - p0[0])
    dy = float(p1[1] - p0[1])
    c, s = cos(float(p0[2])), sin(float(p0[2]))
    return c * dx + s * dy, -s * dx + c * dy, wrap_yaw(float(p1[2] - p0[2]))


def compute_ate_rpe(
    est_poses_odom: np.ndarray,
    gt_poses_odom: np.ndarray,
    *,
    rpe_delta_steps: int = 1,
) -> dict[str, Any]:
    """Compute QA Absolute Trajectory Error (ATE) and Relative Pose Error (RPE).

    Both trajectories must be expressed in the shared `odom` frame initialized at
    episode reset (`[0, 0, 0]`). Strictly for offline QA — never a policy input.
    """
    est = np.asarray(est_poses_odom, dtype=np.float64)
    gt = np.asarray(gt_poses_odom, dtype=np.float64)
    if est.ndim != 2 or est.shape[1] != 3 or gt.shape != est.shape:
        raise ValueError("est_poses_odom and gt_poses_odom must match with shape (T, 3)")
    n = est.shape[0]
    if n < 2:
        raise ValueError("at least 2 pose samples are required for ATE/RPE")
    if rpe_delta_steps < 1 or rpe_delta_steps >= n:
        raise ValueError(f"rpe_delta_steps must be in [1, {n - 1}]")
    if not (np.all(np.isfinite(est)) and np.all(np.isfinite(gt))):
        raise ValueError("trajectories must be finite")

    pos_err = np.hypot(est[:, 0] - gt[:, 0], est[:, 1] - gt[:, 1])
    yaw_err = np.array(
        [abs(wrap_yaw(float(est[i, 2] - gt[i, 2]))) for i in range(n)],
        dtype=np.float64,
    )

    gt_diffs = np.diff(gt[:, :2], axis=0)
    path_length_m = float(np.sum(np.hypot(gt_diffs[:, 0], gt_diffs[:, 1])))

    rpe_trans = []
    rpe_rot = []
    for i in range(n - rpe_delta_steps):
        ex, ey, eyaw = _relative_se2(est[i], est[i + rpe_delta_steps])
        gx, gy, gyaw = _relative_se2(gt[i], gt[i + rpe_delta_steps])
        rpe_trans.append(float(np.hypot(ex - gx, ey - gy)))
        rpe_rot.append(abs(wrap_yaw(eyaw - gyaw)))
    rpe_t = np.asarray(rpe_trans, dtype=np.float64)
    rpe_r = np.asarray(rpe_rot, dtype=np.float64)

    return {
        "channel": "ground_truth_qa_only",
        "inference_input": False,
        "num_samples": n,
        "rpe_delta_steps": rpe_delta_steps,
        "gt_path_length_m": path_length_m,
        "ate_pos_rmse_m": float(np.sqrt(np.mean(pos_err**2))),
        "ate_pos_mean_m": float(np.mean(pos_err)),
        "ate_pos_max_m": float(np.max(pos_err)),
        "ate_pos_final_m": float(pos_err[-1]),
        "ate_yaw_rmse_rad": float(np.sqrt(np.mean(yaw_err**2))),
        "ate_yaw_mean_rad": float(np.mean(yaw_err)),
        "ate_yaw_max_rad": float(np.max(yaw_err)),
        "ate_yaw_final_rad": float(yaw_err[-1]),
        "rpe_trans_rmse_m": float(np.sqrt(np.mean(rpe_t**2))),
        "rpe_trans_mean_m": float(np.mean(rpe_t)),
        "rpe_trans_max_m": float(np.max(rpe_t)),
        "rpe_rot_rmse_rad": float(np.sqrt(np.mean(rpe_r**2))),
        "rpe_rot_mean_rad": float(np.mean(rpe_r)),
        "rpe_rot_max_rad": float(np.max(rpe_r)),
        "final_drift_percent_of_path": (
            float(100.0 * pos_err[-1] / path_length_m)
            if path_length_m > 1e-6
            else None
        ),
    }
