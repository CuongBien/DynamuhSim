"""Calibrated multi-sensor GT visibility (P2.1.08) and offline tracker QA.

Strictly belongs to the privileged ground-truth / offline QA channel
(``channel="ground_truth_only"`` / ``"ground_truth_qa_only"``, ``inference_input=False``).
Never exposed to robot policies or World Model inference.
"""

from __future__ import annotations

from collections.abc import Sequence
from math import atan2, cos, hypot, pi, sin
from typing import Any

import numpy as np

from narrow_nav.core.states import (
    CleanDepthFrame,
    CleanLidarScan,
    GroundTruthState,
)
from narrow_nav.core.types import ROBOT_BASE_FRAME
from narrow_nav.perception.calibration import (
    SensorCalibrationBundle,
    optical_to_depth_pixel,
    robot_base_to_depth_pixel,
)
from narrow_nav.perception.tracker import HumanTracksOutput
from narrow_nav.simulation.depth_config import RgbCalibration
from narrow_nav.simulation.world_geometry import WorldCollision

from .ground_truth import _segment_clear_of_walls


def _world_xy_to_robot_base(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    target_x: float,
    target_y: float,
) -> tuple[float, float]:
    dx = target_x - robot_x
    dy = target_y - robot_y
    c, s = cos(robot_yaw), sin(robot_yaw)
    return c * dx + s * dy, -s * dx + c * dy


def _robot_base_xy_to_world(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    local_x: float,
    local_y: float,
) -> tuple[float, float]:
    c, s = cos(robot_yaw), sin(robot_yaw)
    return robot_x + c * local_x - s * local_y, robot_y + s * local_x + c * local_y


def _segment_clear_of_other_humans(
    p0: tuple[float, float],
    p1: tuple[float, float],
    other_humans: Sequence[tuple[float, float, float]],
) -> bool:
    """Return True iff segment p0->p1 does not pass through any closer human cylinder."""
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    seg_len2 = dx * dx + dy * dy
    if seg_len2 <= 1e-12:
        return True
    for hx, hy, hr in other_humans:
        t = ((hx - p0[0]) * dx + (hy - p0[1]) * dy) / seg_len2
        if t <= 0.02 or t >= 0.98:
            continue
        cx = p0[0] + t * dx
        cy = p0[1] + t * dy
        if (hx - cx) ** 2 + (hy - cy) ** 2 <= (hr * 0.92) ** 2:
            return False
    return True


def _lateral_probe_points(
    origin_xy: tuple[float, float],
    human_xy: tuple[float, float],
    radius_m: float,
    lateral_fraction: float,
) -> tuple[tuple[float, float], ...]:
    """Generate center + left/right silhouette probe points facing the sensor origin."""
    dx = human_xy[0] - origin_xy[0]
    dy = human_xy[1] - origin_xy[1]
    dist = hypot(dx, dy)
    if dist <= 1e-6:
        return (human_xy,)
    ux, uy = dx / dist, dy / dist
    # Perpendicular lateral vector and slight front-surface offset toward sensor.
    px, py = -uy, ux
    lat = radius_m * lateral_fraction
    front = min(radius_m * 0.65, max(0.0, dist - 0.05))
    cx = human_xy[0] - ux * front
    cy = human_xy[1] - uy * front
    return (
        (cx, cy),
        (cx + px * lat, cy + py * lat),
        (cx - px * lat, cy - py * lat),
    )


def compute_rgb_gt_visibility(
    collision: WorldCollision,
    truth: GroundTruthState,
    calibration: SensorCalibrationBundle,
    rgb: RgbCalibration,
    *,
    human_radius_m: float,
    sample_heights_m: tuple[float, ...] = (0.45, 0.85, 1.25),
) -> tuple[str, ...]:
    """Approximate geometric RGB visibility using its own optical frame."""
    depth_rotation, depth_position = calibration.base_to_depth_optical.as_arrays()
    rgb_rotation = depth_rotation @ rgb.rotation_to_depth
    rgb_position = depth_position + depth_rotation @ rgb.translation_to_depth_m
    pose = truth.robot.pose
    origin = _robot_base_xy_to_world(
        pose.x, pose.y, pose.yaw, *rgb_position[:2]
    )
    reasons = []
    for human in truth.humans:
        others = [
            (other.pose.x, other.pose.y, human_radius_m)
            for other in truth.humans
            if other.entity_id != human.entity_id
        ]
        reason = "outside_fov"
        for probe in _lateral_probe_points(
            origin, (human.pose.x, human.pose.y), human_radius_m, 0.6
        ):
            bx, by = _world_xy_to_robot_base(pose.x, pose.y, pose.yaw, *probe)
            points = (np.array([(bx, by, z) for z in sample_heights_m]) - rgb_position) @ rgb_rotation
            u, v, z = optical_to_depth_pixel(points, rgb)
            in_view = (z > 0) & (u >= 0) & (u < rgb.width) & (v >= 0) & (v < rgb.height)
            if not np.any(in_view):
                continue
            if not _segment_clear_of_walls(collision, origin, probe, samples=80):
                if reason == "outside_fov":
                    reason = "occluded_by_wall"
                continue
            if not _segment_clear_of_other_humans(origin, probe, others):
                reason = "occluded_by_human"
                continue
            reason = "visible"
            break
        reasons.append(reason)
    return tuple(reasons)


def compute_calibrated_gt_visibility(
    collision: WorldCollision,
    truth: GroundTruthState,
    calibration: SensorCalibrationBundle,
    *,
    n_max: int,
    human_radius_m: float = 0.25,
    sample_heights_m: tuple[float, ...] = (0.45, 0.85, 1.25),
    lateral_probe_fraction: float = 0.6,
    los_samples: int = 80,
    clean_depth: CleanDepthFrame | None = None,
    clean_lidar: CleanLidarScan | None = None,
    depth_occlusion_margin_m: float = 0.35,
    lidar_occlusion_margin_m: float = 0.35,
) -> dict[str, Any]:
    """Compute per-source and combined calibrated GT visibility (P2.1.08).

    Strictly independent from ``human_valid_mask``: an occluded or out-of-FOV
    human remains valid in GT while having ``human_visibility_mask[i] == False``.
    """
    humans = truth.humans
    n_actors = len(humans)
    if n_actors > n_max:
        raise ValueError(f"scene has {n_actors} humans exceeding n_max={n_max}")

    r_pose = truth.robot.pose
    depth_vis = np.zeros(n_max, dtype=bool)
    lidar_vis = np.zeros(n_max, dtype=bool)
    combined_vis = np.zeros(n_max, dtype=bool)

    depth_reasons: list[str] = ["padding_slot"] * n_max
    lidar_reasons: list[str] = ["padding_slot"] * n_max
    combined_reasons: list[str] = ["padding_slot"] * n_max

    depth_cal = calibration.depth_calibration
    lidar_cfg = calibration.lidar_config

    depth_origin_base = calibration.base_to_depth_optical.translation_m
    depth_origin_world = _robot_base_xy_to_world(
        r_pose.x, r_pose.y, r_pose.yaw, depth_origin_base[0], depth_origin_base[1]
    )
    lidar_origin_base = calibration.base_to_base_scan.translation_m
    lidar_origin_world = _robot_base_xy_to_world(
        r_pose.x, r_pose.y, r_pose.yaw, lidar_origin_base[0], lidar_origin_base[1]
    )

    clean_depth_img: np.ndarray | None = None
    clean_depth_valid: np.ndarray | None = None
    if clean_depth is not None and depth_cal is not None:
        h, w = clean_depth.payload.shape
        if (h, w) == (depth_cal.height, depth_cal.width):
            clean_depth_img = np.asarray(
                clean_depth.payload.values, dtype=np.float64
            ).reshape(h, w)
            clean_depth_valid = (
                np.asarray(clean_depth.payload.valid_mask, dtype=bool).reshape(h, w)
                if clean_depth.payload.valid_mask is not None
                else (clean_depth_img > 0.0)
            )

    clean_lidar_ranges: np.ndarray | None = None
    clean_lidar_valid: np.ndarray | None = None
    if (
        clean_lidar is not None
        and lidar_cfg is not None
        and clean_lidar.payload.shape == (lidar_cfg.num_rays,)
    ):
        clean_lidar_ranges = np.asarray(
            clean_lidar.payload.values, dtype=np.float64
        )
        clean_lidar_valid = (
            np.asarray(clean_lidar.payload.valid_mask, dtype=bool)
            if clean_lidar.payload.valid_mask is not None
            else (clean_lidar_ranges >= lidar_cfg.min_range_m)
        )

    for idx, human in enumerate(humans):
        others = [
            (other.pose.x, other.pose.y, float(human_radius_m))
            for j, other in enumerate(humans)
            if j != idx
        ]

        # 1. Depth camera calibrated visibility (effective frustum + range + wall/human occlusion)
        if depth_cal is None:
            depth_reasons[idx] = "sensor_not_configured"
        else:
            probes_xy = _lateral_probe_points(
                depth_origin_world,
                (human.pose.x, human.pose.y),
                human_radius_m,
                lateral_probe_fraction,
            )
            in_range_any = False
            in_fov_any = False
            wall_clear_any = False
            human_clear_any = False
            sensor_confirmed_any = False

            for px_w, py_w in probes_xy:
                bx, by = _world_xy_to_robot_base(
                    r_pose.x, r_pose.y, r_pose.yaw, px_w, py_w
                )
                for z_h in sample_heights_m:
                    u_f, v_f, z_opt = robot_base_to_depth_pixel(
                        np.array([bx, by, z_h], dtype=np.float64), calibration
                    )
                    z_val = float(z_opt)
                    if not (
                        calibration.depth_min_range_m
                        <= z_val
                        <= calibration.depth_max_range_m
                    ):
                        continue
                    in_range_any = True
                    u_val, v_val = float(u_f), float(v_f)
                    if not (0.0 <= u_val < depth_cal.width and 0.0 <= v_val < depth_cal.height):
                        continue
                    in_fov_any = True
                    if not _segment_clear_of_walls(
                        collision, depth_origin_world, (px_w, py_w), samples=los_samples
                    ):
                        continue
                    wall_clear_any = True
                    if not _segment_clear_of_other_humans(
                        depth_origin_world, (px_w, py_w), others
                    ):
                        continue
                    human_clear_any = True
                    if clean_depth_img is not None and clean_depth_valid is not None:
                        ui = min(depth_cal.width - 1, max(0, round(u_val)))
                        vi = min(depth_cal.height - 1, max(0, round(v_val)))
                        u0, u1 = max(0, ui - 1), min(depth_cal.width, ui + 2)
                        v0, v1 = max(0, vi - 1), min(depth_cal.height, vi + 2)
                        patch_v = clean_depth_valid[v0:v1, u0:u1]
                        if np.any(patch_v):
                            d_vals = clean_depth_img[v0:v1, u0:u1][patch_v]
                            # Pixel is occluded if every foreground depth hit is closer than target.
                            if float(np.max(d_vals)) + depth_occlusion_margin_m < z_val:
                                continue
                    sensor_confirmed_any = True
                    break
                if sensor_confirmed_any:
                    break

            if sensor_confirmed_any:
                depth_vis[idx] = True
                depth_reasons[idx] = "visible"
            elif not in_range_any:
                # Distinguish behind-camera/outside-FOV from pure out-of-range distance.
                bx_c, by_c = _world_xy_to_robot_base(
                    r_pose.x, r_pose.y, r_pose.yaw, human.pose.x, human.pose.y
                )
                dist_cam = hypot(
                    bx_c - depth_origin_base[0], by_c - depth_origin_base[1]
                )
                if bx_c - depth_origin_base[0] <= 0.0:
                    depth_reasons[idx] = "outside_fov"
                elif (
                    dist_cam > calibration.depth_max_range_m + human_radius_m
                    or dist_cam < calibration.depth_min_range_m
                ):
                    depth_reasons[idx] = "out_of_range"
                else:
                    depth_reasons[idx] = "outside_fov"
            elif not in_fov_any:
                depth_reasons[idx] = "outside_fov"
            elif not wall_clear_any:
                depth_reasons[idx] = "occluded_by_wall"
            elif not human_clear_any:
                depth_reasons[idx] = "occluded_by_human"
            else:
                depth_reasons[idx] = "occluded_by_foreground_depth"

        # 2. 2D LiDAR calibrated visibility (360-deg planar scan + range + wall/human occlusion)
        if lidar_cfg is None:
            lidar_reasons[idx] = "sensor_not_configured"
        else:
            probes_xy = _lateral_probe_points(
                lidar_origin_world,
                (human.pose.x, human.pose.y),
                human_radius_m,
                lateral_probe_fraction,
            )
            span_rad = lidar_cfg.num_rays * lidar_cfg.angle_increment_rad
            full_circle = span_rad >= 2.0 * pi - 1e-4

            in_range_any = False
            in_fov_any = False
            wall_clear_any = False
            human_clear_any = False
            sensor_confirmed_any = False

            for px_w, py_w in probes_xy:
                bx, by = _world_xy_to_robot_base(
                    r_pose.x, r_pose.y, r_pose.yaw, px_w, py_w
                )
                sx = bx - lidar_origin_base[0]
                sy = by - lidar_origin_base[1]
                rng = hypot(sx, sy)
                if not (lidar_cfg.min_range_m <= rng <= lidar_cfg.max_range_m):
                    continue
                in_range_any = True
                ang = atan2(sy, sx)
                if ang < 0.0:
                    ang += 2.0 * pi
                rel_ang = (ang - lidar_cfg.angle_min_rad) % (2.0 * pi)
                if not full_circle and rel_ang > span_rad:
                    continue
                in_fov_any = True
                if not _segment_clear_of_walls(
                    collision, lidar_origin_world, (px_w, py_w), samples=los_samples
                ):
                    continue
                wall_clear_any = True
                if not _segment_clear_of_other_humans(
                    lidar_origin_world, (px_w, py_w), others
                ):
                    continue
                human_clear_any = True
                if clean_lidar_ranges is not None and clean_lidar_valid is not None:
                    ray_idx = round(rel_ang / lidar_cfg.angle_increment_rad) % lidar_cfg.num_rays
                    if clean_lidar_valid[ray_idx]:
                        ray_r = float(clean_lidar_ranges[ray_idx])
                        if ray_r + lidar_occlusion_margin_m < rng:
                            continue
                sensor_confirmed_any = True
                break

            if sensor_confirmed_any:
                lidar_vis[idx] = True
                lidar_reasons[idx] = "visible"
            elif not in_range_any:
                lidar_reasons[idx] = "out_of_range"
            elif not in_fov_any:
                lidar_reasons[idx] = "outside_fov"
            elif not wall_clear_any:
                lidar_reasons[idx] = "occluded_by_wall"
            elif not human_clear_any:
                lidar_reasons[idx] = "occluded_by_human"
            else:
                lidar_reasons[idx] = "occluded_by_foreground_lidar"

        # 3. Combined sensor visibility (OR across configured calibrated onboard sensors)
        combined_vis[idx] = bool(depth_vis[idx] or lidar_vis[idx])
        if combined_vis[idx]:
            if depth_vis[idx] and lidar_vis[idx]:
                combined_reasons[idx] = "visible_depth_and_lidar"
            elif depth_vis[idx]:
                combined_reasons[idx] = "visible_depth_only"
            else:
                combined_reasons[idx] = "visible_lidar_only"
        else:
            combined_reasons[idx] = f"depth:{depth_reasons[idx]}|lidar:{lidar_reasons[idx]}"

    return {
        "human_visibility_mask": combined_vis,
        "depth_visibility_mask": depth_vis,
        "lidar_visibility_mask": lidar_vis,
        "depth_reasons": tuple(depth_reasons),
        "lidar_reasons": tuple(lidar_reasons),
        "visibility_reasons": tuple(combined_reasons),
        "visibility_status": "calibrated_multi_sensor_visibility",
        "combined_rule": "depth_or_lidar",
        "calibration_summary": calibration.summary_dict(),
        "channel": "ground_truth_only",
        "inference_input": False,
    }


def evaluate_tracker_against_gt(
    track_outputs: Sequence[HumanTracksOutput],
    truth_sequence: Sequence[GroundTruthState],
    *,
    gt_visibility_masks: Sequence[np.ndarray] | None = None,
    match_threshold_m: float = 0.75,
) -> dict[str, Any]:
    """Offline QA evaluation of onboard sensor human tracks against GT trajectories.

    Strictly offline QA (never passed to policies). Evaluates position RMSE/mean/max,
    velocity RMSE, visible recall, precision, track ID switches, and occlusion loss.
    """
    if len(track_outputs) != len(truth_sequence):
        raise ValueError("track_outputs and truth_sequence must have equal length")
    if gt_visibility_masks is not None and len(gt_visibility_masks) != len(truth_sequence):
        raise ValueError("gt_visibility_masks must match truth_sequence length")

    pos_errors: list[float] = []
    vel_errors: list[float] = []
    total_tracks = 0
    matched_tracks = 0
    total_gt_all = 0
    total_gt_visible = 0
    matched_gt_visible = 0
    occluded_gt_total = 0
    occluded_gt_active_visible_track = 0

    last_track_id_by_actor: dict[str, int] = {}
    id_switches = 0

    for step_idx, (trk_out, truth) in enumerate(
        zip(track_outputs, truth_sequence, strict=True)
    ):
        r_pose = truth.robot.pose
        c, s = cos(r_pose.yaw), sin(r_pose.yaw)

        # Express GT humans in robot_base frame for direct comparison with robot_base tracks.
        gt_entries: list[tuple[int, str, np.ndarray, np.ndarray, bool]] = []
        vis_mask = (
            gt_visibility_masks[step_idx]
            if gt_visibility_masks is not None
            else np.ones(len(truth.humans), dtype=bool)
        )
        for h_idx, human in enumerate(truth.humans):
            bx, by = _world_xy_to_robot_base(
                r_pose.x, r_pose.y, r_pose.yaw, human.pose.x, human.pose.y
            )
            # Rotate world human velocity into robot_base orientation (matches tracker frame).
            vx_w, vy_w = human.velocity.linear_x, human.velocity.linear_y
            vx_b = c * vx_w + s * vy_w
            vy_b = -s * vx_w + c * vy_w
            is_vis = bool(vis_mask[h_idx]) if h_idx < len(vis_mask) else True
            gt_entries.append(
                (
                    h_idx,
                    human.entity_id,
                    np.array([bx, by], dtype=np.float64),
                    np.array([vx_b, vy_b], dtype=np.float64),
                    is_vis,
                )
            )
            total_gt_all += 1
            if is_vis:
                total_gt_visible += 1
            else:
                occluded_gt_total += 1

        if trk_out.status != "valid" or trk_out.frame_id != ROBOT_BASE_FRAME:
            continue

        active_slots = np.flatnonzero(trk_out.valid_mask)
        total_tracks += len(active_slots)

        pairs: list[tuple[float, int, int]] = []
        for s_pos, slot_idx in enumerate(active_slots):
            t_pos = trk_out.tracks[slot_idx, :2]
            for g_pos, (_, _, g_xy, _, _) in enumerate(gt_entries):
                dist = float(np.hypot(t_pos[0] - g_xy[0], t_pos[1] - g_xy[1]))
                if dist <= match_threshold_m:
                    pairs.append((dist, s_pos, g_pos))
        pairs.sort(key=lambda item: item[0])

        used_s: set[int] = set()
        used_g: set[int] = set()
        for dist, s_pos, g_pos in pairs:
            if s_pos in used_s or g_pos in used_g:
                continue
            used_s.add(s_pos)
            used_g.add(g_pos)
            slot_idx = int(active_slots[s_pos])
            row = trk_out.tracks[slot_idx]
            tid = round(float(row[4]))
            vis_flag = bool(row[5] > 0.5)
            _, aid, _, g_vel, is_vis = gt_entries[g_pos]

            matched_tracks += 1
            pos_errors.append(dist)
            vel_errors.append(
                float(np.hypot(row[2] - g_vel[0], row[3] - g_vel[1]))
            )
            if is_vis:
                matched_gt_visible += 1
            elif vis_flag:
                occluded_gt_active_visible_track += 1

            prev_tid = last_track_id_by_actor.get(aid)
            if prev_tid is not None and prev_tid != tid:
                id_switches += 1
            last_track_id_by_actor[aid] = tid

    pos_arr = np.asarray(pos_errors, dtype=np.float64)
    vel_arr = np.asarray(vel_errors, dtype=np.float64)
    return {
        "channel": "ground_truth_qa_only",
        "inference_input": False,
        "frames_evaluated": len(truth_sequence),
        "match_threshold_m": float(match_threshold_m),
        "matched_pairs": matched_tracks,
        "total_active_tracks": total_tracks,
        "total_gt_instances": total_gt_all,
        "total_gt_visible_instances": total_gt_visible,
        "matched_gt_visible_instances": matched_gt_visible,
        "position_rmse_m": (
            float(np.sqrt(np.mean(pos_arr**2))) if len(pos_arr) else None
        ),
        "position_mean_m": float(np.mean(pos_arr)) if len(pos_arr) else None,
        "position_max_m": float(np.max(pos_arr)) if len(pos_arr) else None,
        "velocity_rmse_mps": (
            float(np.sqrt(np.mean(vel_arr**2))) if len(vel_arr) else None
        ),
        "recall_visible": (
            float(matched_gt_visible / total_gt_visible)
            if total_gt_visible > 0
            else None
        ),
        "recall_all": (
            float(matched_tracks / total_gt_all) if total_gt_all > 0 else None
        ),
        "precision": (
            float(matched_tracks / total_tracks) if total_tracks > 0 else None
        ),
        "id_switches": int(id_switches),
        "occluded_gt_instances": int(occluded_gt_total),
        "occluded_false_visible_tracks": int(occluded_gt_active_visible_track),
    }
