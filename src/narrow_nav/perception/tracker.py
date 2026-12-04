"""Onboard sensor-only multi-human tracker (LiDAR + Depth + Odometry, zero GT).

Produces optional P2.2 ``obs_human_tracks`` strictly from causal onboard sensor
observations (``lidar``, ``depth``, ``odometry``). Never consumes
``GroundTruthState``, clean sensor references, or simulator actor IDs.

Profiles that disable tracking must publish an explicit disabled status and mask
via ``disabled_human_tracks_output`` rather than silently omitting the channel or
substituting ground-truth positions.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, hypot, sin
from typing import Any, Literal

import numpy as np

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.observations import SensorObservation
from narrow_nav.core.types import ROBOT_BASE_FRAME
from narrow_nav.core.validation import finite, integer, positive, require_type
from narrow_nav.simulation.depth_config import DEPTH_SENSOR_ID
from narrow_nav.simulation.lidar_config import LIDAR_SENSOR_ID
from narrow_nav.simulation.proprioception_config import (
    ODOMETRY_FRAME_ID,
    ODOMETRY_SENSOR_ID,
    parse_odometry_payload,
)

from .calibration import (
    SensorCalibrationBundle,
    depth_pixel_to_robot_base,
    lidar_scan_to_robot_base_xy,
    odom_to_robot_base_xy,
    robot_base_to_depth_pixel,
    robot_base_to_odom_xy,
)
from .synchronizer import SynchronizedFrame

TRACK_COLUMNS: tuple[str, ...] = (
    "x_m",
    "y_m",
    "vx_mps",
    "vy_mps",
    "track_id",
    "visibility_flag",
)


@dataclass(frozen=True, slots=True)
class TrackerConfig:
    """Configuration for the onboard sensor-only human tracker."""

    enabled: bool = True
    mode: Literal["sensor_lidar_depth_kf_v1", "disabled"] = "sensor_lidar_depth_kf_v1"
    n_max: int = 6
    output_frame: Literal["robot_base", "odom"] = ROBOT_BASE_FRAME
    lidar_cluster_jump_m: float = 0.24
    lidar_max_index_gap: int = 2
    lidar_min_cluster_points: int = 2
    lidar_wall_line_min_length_m: float = 0.90
    lidar_wall_line_max_rmse_m: float = 0.045
    lidar_wall_inlier_dist_m: float = 0.085
    lidar_min_human_width_m: float = 0.06
    lidar_max_human_width_m: float = 0.85
    lidar_radial_offset_max_m: float = 0.21
    use_depth_fusion: bool = True
    depth_z_min_m: float = 0.35
    depth_z_max_m: float = 1.45
    depth_match_tolerance_m: float = 0.45
    gating_distance_m: float = 0.80
    min_confirm_hits: int = 2
    max_missed_ticks: int = 5
    process_accel_sigma_mps2: float = 1.5
    measurement_pos_sigma_m: float = 0.08
    coast_velocity_decay: float = 0.85

    def __post_init__(self) -> None:
        require_type(self.enabled, bool, "tracker.enabled")
        if self.mode not in ("sensor_lidar_depth_kf_v1", "disabled"):
            raise ConfigurationError(f"unsupported tracker mode {self.mode!r}")
        if self.output_frame not in (ROBOT_BASE_FRAME, ODOMETRY_FRAME_ID):
            raise ConfigurationError(
                f"tracker output_frame must be {ROBOT_BASE_FRAME!r} or {ODOMETRY_FRAME_ID!r}"
            )
        integer(self.n_max, "tracker.n_max", minimum=1)
        positive(self.lidar_cluster_jump_m, "tracker.lidar_cluster_jump_m")
        integer(self.lidar_max_index_gap, "tracker.lidar_max_index_gap", minimum=1)
        integer(
            self.lidar_min_cluster_points, "tracker.lidar_min_cluster_points", minimum=1
        )
        positive(
            self.lidar_wall_line_min_length_m, "tracker.lidar_wall_line_min_length_m"
        )
        positive(self.lidar_wall_line_max_rmse_m, "tracker.lidar_wall_line_max_rmse_m")
        positive(self.lidar_wall_inlier_dist_m, "tracker.lidar_wall_inlier_dist_m")
        positive(self.lidar_min_human_width_m, "tracker.lidar_min_human_width_m")
        positive(self.lidar_max_human_width_m, "tracker.lidar_max_human_width_m")
        if self.lidar_min_human_width_m >= self.lidar_max_human_width_m:
            raise ConfigurationError("lidar_min_human_width_m must be < max")
        if finite(self.lidar_radial_offset_max_m, "lidar_radial_offset_max_m") < 0:
            raise ConfigurationError("lidar_radial_offset_max_m must be nonnegative")
        require_type(self.use_depth_fusion, bool, "tracker.use_depth_fusion")
        positive(self.gating_distance_m, "tracker.gating_distance_m")
        integer(self.min_confirm_hits, "tracker.min_confirm_hits", minimum=1)
        integer(self.max_missed_ticks, "tracker.max_missed_ticks", minimum=0)
        positive(self.process_accel_sigma_mps2, "tracker.process_accel_sigma_mps2")
        positive(self.measurement_pos_sigma_m, "tracker.measurement_pos_sigma_m")
        if not 0.0 <= finite(self.coast_velocity_decay, "coast_velocity_decay") <= 1.0:
            raise ConfigurationError("coast_velocity_decay must be in [0, 1]")


@dataclass(frozen=True, slots=True)
class HumanTracksOutput:
    """Published onboard human tracks matching P2.2 ``obs_human_tracks``."""

    status: Literal["valid", "disabled_in_profile", "missing_sensors"]
    mode: str
    frame_id: str
    timestamp_ns: int
    n_max: int
    tracks: np.ndarray  # (n_max, 6): [x, y, vx, vy, track_id, visibility_flag]
    valid_mask: np.ndarray  # (n_max,) bool
    covariances: np.ndarray  # (n_max, 4, 4) float64
    ages: np.ndarray  # (n_max,) int64
    missed_ticks: np.ndarray  # (n_max,) int64
    source_capture_times_ns: tuple[tuple[str, int | None], ...] = ()
    reason: str | None = None
    channel: str = "observation_only"
    columns: tuple[str, ...] = TRACK_COLUMNS
    num_raw_detections: int = 0
    num_depth_confirmed: int = 0
    cumulative_tracks_created: int = 0
    cumulative_tracks_lost: int = 0

    def to_summary_dict(self) -> dict[str, Any]:
        active_indices = np.flatnonzero(self.valid_mask)
        active = []
        for idx in active_indices:
            row = self.tracks[idx]
            active.append(
                {
                    "slot": int(idx),
                    "track_id": round(float(row[4])),
                    "x_m": float(row[0]),
                    "y_m": float(row[1]),
                    "vx_mps": float(row[2]),
                    "vy_mps": float(row[3]),
                    "visibility_flag": bool(row[5] > 0.5),
                    "age_ticks": int(self.ages[idx]),
                    "missed_ticks": int(self.missed_ticks[idx]),
                    "pos_std_m": [
                        float(np.sqrt(max(0.0, self.covariances[idx, 0, 0]))),
                        float(np.sqrt(max(0.0, self.covariances[idx, 1, 1]))),
                    ],
                }
            )
        return {
            "status": self.status,
            "mode": self.mode,
            "frame_id": self.frame_id,
            "timestamp_ns": self.timestamp_ns,
            "n_max": self.n_max,
            "reason": self.reason,
            "channel": self.channel,
            "source_capture_times_ns": dict(self.source_capture_times_ns),
            "num_active_tracks": len(active),
            "num_raw_detections": self.num_raw_detections,
            "num_depth_confirmed": self.num_depth_confirmed,
            "cumulative_tracks_created": self.cumulative_tracks_created,
            "cumulative_tracks_lost": self.cumulative_tracks_lost,
            "active_tracks": active,
        }


def disabled_human_tracks_output(
    timestamp_ns: int,
    *,
    n_max: int = 6,
    frame_id: str = ROBOT_BASE_FRAME,
) -> HumanTracksOutput:
    """Explicit disabled-profile output so consumers never mistake absence for empty scene."""
    integer(timestamp_ns, "timestamp_ns", minimum=0)
    integer(n_max, "n_max", minimum=1)
    return HumanTracksOutput(
        status="disabled_in_profile",
        mode="disabled",
        frame_id=frame_id,
        timestamp_ns=timestamp_ns,
        n_max=n_max,
        tracks=np.zeros((n_max, 6), dtype=np.float64),
        valid_mask=np.zeros(n_max, dtype=bool),
        covariances=np.zeros((n_max, 4, 4), dtype=np.float64),
        ages=np.zeros(n_max, dtype=np.int64),
        missed_ticks=np.zeros(n_max, dtype=np.int64),
        source_capture_times_ns=(),
        reason="human_tracking_disabled_in_profile",
        channel="observation_only",
    )


@dataclass
class _KalmanTrack:
    track_id: int
    state: np.ndarray  # [x, y, vx, vy] in odom frame
    cov: np.ndarray  # (4, 4) in odom frame
    hits: int = 1
    age_ticks: int = 1
    missed_ticks: int = 0
    visible_now: bool = True
    confirmed: bool = False


def _fit_line_pca(points: np.ndarray) -> tuple[np.ndarray, float, float, float]:
    """Fit 2D line via PCA; return ``(unit_normal, offset_d, span_m, minor_rmse_m)``."""
    mean = np.mean(points, axis=0)
    centered = points - mean
    cov = (centered.T @ centered) / max(1, len(points))
    _eigvals, eigvecs = np.linalg.eigh(cov)
    # eigvals[0] <= eigvals[1]
    normal = eigvecs[:, 0]
    tangent = eigvecs[:, 1]
    proj_t = centered @ tangent
    span = float(np.max(proj_t) - np.min(proj_t))
    proj_n = centered @ normal
    rmse = float(np.sqrt(np.mean(proj_n**2)))
    offset = float(np.dot(normal, mean))
    return normal, offset, span, rmse


def _split_corner_cluster(points: np.ndarray, *, corner_dot_max: float = 0.78) -> list[np.ndarray]:
    """Split ordered LiDAR returns at sharp corners, including short wall fragments."""
    n = len(points)
    if n < 5:
        return [points]
    # Short fragments can have only one return on one side of the corner.
    win = 1 if n < 8 else 3
    split_indices: list[int] = []
    for i in range(win, n - win):
        v_prev = points[i] - points[i - win]
        v_next = points[i + win] - points[i]
        n1 = float(np.hypot(v_prev[0], v_prev[1]))
        n2 = float(np.hypot(v_next[0], v_next[1]))
        if n1 < 0.05 or n2 < 0.05:
            continue
        dot = float((v_prev[0] * v_next[0] + v_prev[1] * v_next[1]) / (n1 * n2))
        if dot < corner_dot_max and (not split_indices or i - split_indices[-1] >= win):
            split_indices.append(i)
    if not split_indices:
        return [points]
    segments: list[np.ndarray] = []
    start = 0
    for idx in split_indices:
        seg = points[start : idx + 1]
        if len(seg) >= 2:
            segments.append(seg)
        start = idx
    tail = points[start:]
    if len(tail) >= 2:
        segments.append(tail)
    return segments


def _cluster_lidar_points(
    points_base_xy: np.ndarray,
    valid_mask: np.ndarray,
    *,
    jump_m: float,
    max_index_gap: int,
) -> list[np.ndarray]:
    """Segment ordered 360-degree LiDAR points into Euclidean clusters with wrap-around."""
    n_rays = len(points_base_xy)
    valid_indices = np.flatnonzero(valid_mask)
    if len(valid_indices) == 0:
        return []

    raw_clusters: list[list[int]] = [[int(valid_indices[0])]]
    for idx in valid_indices[1:]:
        idx_int = int(idx)
        prev_idx = raw_clusters[-1][-1]
        gap = idx_int - prev_idx
        p_curr = points_base_xy[idx_int]
        p_prev = points_base_xy[prev_idx]
        dist = hypot(float(p_curr[0] - p_prev[0]), float(p_curr[1] - p_prev[1]))
        if gap <= max_index_gap and dist <= jump_m:
            raw_clusters[-1].append(idx_int)
        else:
            raw_clusters.append([idx_int])

    # Circular merge across the last ray and ray zero.
    if len(raw_clusters) >= 2:
        first_idx = raw_clusters[0][0]
        last_idx = raw_clusters[-1][-1]
        wrap_gap = (n_rays - last_idx) + first_idx
        p_first = points_base_xy[first_idx]
        p_last = points_base_xy[last_idx]
        wrap_dist = hypot(float(p_first[0] - p_last[0]), float(p_first[1] - p_last[1]))
        if wrap_gap <= max_index_gap and wrap_dist <= jump_m:
            raw_clusters[0] = raw_clusters[-1] + raw_clusters[0]
            raw_clusters.pop()

    out: list[np.ndarray] = []
    for idxs in raw_clusters:
        pts = points_base_xy[idxs]
        out.extend(_split_corner_cluster(pts))
    return out


def _detect_humans_from_lidar_and_depth(
    lidar_sample: SensorObservation,
    depth_sample: SensorObservation | None,
    calibration: SensorCalibrationBundle,
    config: TrackerConfig,
) -> tuple[list[np.ndarray], int]:
    """Detect human XY centers in ``robot_base`` purely from onboard LiDAR + Depth."""
    if lidar_sample.payload is None or calibration.lidar_config is None:
        return [], 0
    ranges = np.asarray(lidar_sample.payload.values, dtype=np.float64)
    valid = (
        np.asarray(lidar_sample.payload.valid_mask, dtype=bool)
        if lidar_sample.payload.valid_mask is not None
        else None
    )
    pts_base, mask = lidar_scan_to_robot_base_xy(ranges, valid, calibration)
    clusters = _cluster_lidar_points(
        pts_base,
        mask,
        jump_m=config.lidar_cluster_jump_m,
        max_index_gap=config.lidar_max_index_gap,
    )

    # Pass 1: identify dominant straight static walls from long collinear clusters.
    wall_lines: list[tuple[np.ndarray, float]] = []
    cluster_stats: list[tuple[np.ndarray, np.ndarray, float, float, float]] = []
    for pts in clusters:
        if len(pts) < config.lidar_min_cluster_points:
            continue
        normal, offset, span, rmse = _fit_line_pca(pts)
        cluster_stats.append((pts, normal, offset, span, rmse))
        if (
            span >= config.lidar_wall_line_min_length_m
            and rmse <= config.lidar_wall_line_max_rmse_m
        ):
            wall_lines.append((normal, offset))

    # Optional depth image prepared for foreground confirmation/refinement.
    depth_img: np.ndarray | None = None
    depth_valid: np.ndarray | None = None
    if (
        config.use_depth_fusion
        and depth_sample is not None
        and depth_sample.status == "valid"
        and depth_sample.payload is not None
        and calibration.depth_calibration is not None
    ):
        h, w = depth_sample.payload.shape
        depth_img = np.asarray(depth_sample.payload.values, dtype=np.float64).reshape(h, w)
        if depth_sample.payload.valid_mask is not None:
            depth_valid = np.asarray(depth_sample.payload.valid_mask, dtype=bool).reshape(
                h, w
            )
        else:
            depth_valid = (
                np.isfinite(depth_img)
                & (depth_img >= calibration.depth_min_range_m)
                & (depth_img <= calibration.depth_max_range_m)
            )

    scanner_xy = np.asarray(calibration.base_to_base_scan.translation_m[:2], dtype=np.float64)
    detections: list[np.ndarray] = []
    depth_confirmed_count = 0

    for pts, _, _, span, rmse in cluster_stats:
        if not (config.lidar_min_human_width_m <= span <= config.lidar_max_human_width_m):
            continue

        # Reject broken wall fragments or short flat wall-corner returns attached to a wall line.
        on_wall = False
        for w_norm, w_off in wall_lines:
            perp = np.abs(pts @ w_norm - w_off)
            if (
                float(np.mean(perp)) <= config.lidar_wall_inlier_dist_m
                and float(np.max(perp)) <= config.lidar_wall_inlier_dist_m * 1.4
                and rmse <= 0.032
            ):
                on_wall = True
                break
            if (
                len(pts) <= 4
                and span < 0.24
                and rmse < 0.012
                and float(np.min(perp)) <= 0.10
            ):
                on_wall = True
                break
        if on_wall:
            continue

        # Reject wide flat wall segments / passing-bay side walls (near-zero curvature).
        if span > 0.65 and rmse < 0.022:
            continue
        # Reject short, perfectly flat facets such as door-jamb end faces (span ~0.25 m),
        # which fall between the short-corner rule (< 0.24 m) and the bulge test (>= 0.28 m).
        # A 0.25 m human arc with chord >= 0.20 m keeps a PCA minor RMSE >= ~6 mm, and the
        # leg capsules seen at LiDAR height span well under 0.20 m.
        if len(pts) >= 6 and span >= 0.20 and rmse < 0.002:
            continue
        if len(pts) >= 4 and span >= 0.28 and rmse < 0.018:
            # Check convex radial bulge toward scanner: a curved human arc bulges toward
            # the scanner relative to its chord midpoint, whereas a flat wall does not.
            chord_mid = 0.5 * (pts[0] + pts[-1])
            mid_pt = pts[len(pts) // 2]
            d_chord = hypot(
                float(chord_mid[0] - scanner_xy[0]), float(chord_mid[1] - scanner_xy[1])
            )
            d_mid = hypot(
                float(mid_pt[0] - scanner_xy[0]), float(mid_pt[1] - scanner_xy[1])
            )
            bulge_toward_scanner = d_chord - d_mid
            if bulge_toward_scanner < 0.025:
                continue

        centroid = np.mean(pts, axis=0)
        ray_vec = centroid - scanner_xy
        ray_dist = float(np.hypot(ray_vec[0], ray_vec[1]))
        if ray_dist < 1e-4:
            continue
        ray_unit = ray_vec / ray_dist

        # Compensate front-surface LiDAR bias toward human torso/cylinder center.
        radial_offset = min(config.lidar_radial_offset_max_m, max(0.06, 0.45 * span))
        est_xy = centroid + ray_unit * radial_offset

        # Optional onboard Depth foreground cross-check / refinement (no GT!).
        if depth_img is not None and depth_valid is not None and calibration.depth_calibration is not None:
            cal = calibration.depth_calibration
            probe_base = np.array([est_xy[0], est_xy[1], 0.85], dtype=np.float64)
            u_f, v_f, z_opt = robot_base_to_depth_pixel(probe_base, calibration)
            z_val = float(z_opt)
            if (
                calibration.depth_min_range_m <= z_val <= calibration.depth_max_range_m
                and np.isfinite(u_f)
                and np.isfinite(v_f)
            ):
                u_i, v_i = round(float(u_f)), round(float(v_f))
            else:
                u_i, v_i = -1, -1
            if (
                calibration.depth_min_range_m <= z_val <= calibration.depth_max_range_m
                and 0 <= u_i < cal.width
                and 0 <= v_i < cal.height
            ):
                u0, u1 = max(0, u_i - 4), min(cal.width, u_i + 5)
                v0, v1 = max(0, v_i - 10), min(cal.height, v_i + 11)
                patch_d = depth_img[v0:v1, u0:u1]
                patch_m = depth_valid[v0:v1, u0:u1]
                if np.any(patch_m):
                    ys_p, xs_p = np.nonzero(patch_m)
                    uu = (xs_p + u0).astype(np.float64)
                    vv = (ys_p + v0).astype(np.float64)
                    dd = patch_d[ys_p, xs_p]
                    pts_3d = depth_pixel_to_robot_base(uu, vv, dd, calibration)
                    torso_mask = (
                        (pts_3d[:, 2] >= config.depth_z_min_m)
                        & (pts_3d[:, 2] <= config.depth_z_max_m)
                    )
                    if np.any(torso_mask):
                        torso_xy = pts_3d[torso_mask, :2]
                        dists = np.hypot(
                            torso_xy[:, 0] - est_xy[0], torso_xy[:, 1] - est_xy[1]
                        )
                        close = torso_xy[dists <= config.depth_match_tolerance_m]
                        if len(close) >= 3:
                            depth_confirmed_count += 1
                            # Subtle 20% blend with depth foreground center for stability.
                            depth_med = np.median(close, axis=0)
                            depth_vec = depth_med - scanner_xy
                            d_norm = float(np.hypot(depth_vec[0], depth_vec[1]))
                            if d_norm > 1e-4:
                                depth_center = depth_med + (depth_vec / d_norm) * min(
                                    0.18, radial_offset
                                )
                                est_xy = 0.80 * est_xy + 0.20 * depth_center

        detections.append(est_xy)

    # Merge any duplicate adjacent detections closer than 0.42 m (e.g. left/right leg pair).
    merged: list[np.ndarray] = []
    used = [False] * len(detections)
    for i in range(len(detections)):
        if used[i]:
            continue
        group = [detections[i]]
        used[i] = True
        for j in range(i + 1, len(detections)):
            if used[j]:
                continue
            if float(np.hypot(*(detections[j] - detections[i]))) <= 0.42:
                group.append(detections[j])
                used[j] = True
        merged.append(np.mean(group, axis=0))

    return merged, depth_confirmed_count


def _assign_detections(
    tracks: list[_KalmanTrack],
    detections_odom: list[np.ndarray],
    *,
    gating_distance_m: float,
) -> tuple[list[tuple[int, int]], list[int], list[int]]:
    """Minimum-distance greedy gated assignment between tracks and detections."""
    if not tracks or not detections_odom:
        return [], list(range(len(tracks))), list(range(len(detections_odom)))

    pairs: list[tuple[float, int, int]] = []
    for ti, trk in enumerate(tracks):
        for di, det in enumerate(detections_odom):
            dist = hypot(
                float(trk.state[0] - det[0]), float(trk.state[1] - det[1])
            )
            if dist <= gating_distance_m:
                pairs.append((dist, ti, di))
    pairs.sort(key=lambda item: item[0])

    matched: list[tuple[int, int]] = []
    used_t: set[int] = set()
    used_d: set[int] = set()
    for _, ti, di in pairs:
        if ti in used_t or di in used_d:
            continue
        matched.append((ti, di))
        used_t.add(ti)
        used_d.add(di)

    unmatched_t = [i for i in range(len(tracks)) if i not in used_t]
    unmatched_d = [j for j in range(len(detections_odom)) if j not in used_d]
    return matched, unmatched_t, unmatched_d


class SensorHumanTracker:
    """Causal constant-velocity multi-human tracker driven strictly by onboard sensors."""

    def __init__(
        self,
        calibration: SensorCalibrationBundle,
        config: TrackerConfig | None = None,
    ) -> None:
        self._calibration = calibration
        self._config = config if config is not None else TrackerConfig()
        self._tracks: list[_KalmanTrack] = []
        self._next_track_id: int = 1
        self._last_update_ns: int | None = None
        self._last_lidar_capture_ns: int | None = None
        self._tracks_created: int = 0
        self._tracks_lost: int = 0

    @property
    def config(self) -> TrackerConfig:
        return self._config

    def reset(self) -> None:
        """Reset all track state cleanly between episodes."""
        self._tracks.clear()
        self._next_track_id = 1
        self._last_update_ns = None
        self._last_lidar_capture_ns = None
        self._tracks_created = 0
        self._tracks_lost = 0

    def update(self, frame: SynchronizedFrame) -> HumanTracksOutput:
        """Update track estimates strictly from a causal ``SynchronizedFrame``."""
        require_type(frame, SynchronizedFrame, "frame")
        t_ns = frame.query_time_ns
        cfg = self._config

        if not cfg.enabled or cfg.mode == "disabled":
            return disabled_human_tracks_output(
                t_ns, n_max=cfg.n_max, frame_id=cfg.output_frame
            )

        lidar_sample = (
            frame.sample(LIDAR_SENSOR_ID)
            if any(s.sensor_id == LIDAR_SENSOR_ID for s in frame.slots)
            else None
        )
        depth_sample = (
            frame.sample(DEPTH_SENSOR_ID)
            if any(s.sensor_id == DEPTH_SENSOR_ID for s in frame.slots)
            else None
        )
        odom_sample = (
            frame.sample(ODOMETRY_SENSOR_ID)
            if any(s.sensor_id == ODOMETRY_SENSOR_ID for s in frame.slots)
            else None
        )

        # Enforce strict causality defensively on all consumed observations.
        for sample in (lidar_sample, depth_sample, odom_sample):
            if sample is not None and sample.available_time_ns > t_ns:
                raise ContractError("tracker received future sensor sample")

        source_times = (
            (LIDAR_SENSOR_ID, lidar_sample.capture_time_ns if lidar_sample else None),
            (DEPTH_SENSOR_ID, depth_sample.capture_time_ns if depth_sample else None),
            (ODOMETRY_SENSOR_ID, odom_sample.capture_time_ns if odom_sample else None),
        )

        if lidar_sample is None or odom_sample is None or odom_sample.payload is None:
            return HumanTracksOutput(
                status="missing_sensors",
                mode=cfg.mode,
                frame_id=cfg.output_frame,
                timestamp_ns=t_ns,
                n_max=cfg.n_max,
                tracks=np.zeros((cfg.n_max, 6), dtype=np.float64),
                valid_mask=np.zeros(cfg.n_max, dtype=bool),
                covariances=np.zeros((cfg.n_max, 4, 4), dtype=np.float64),
                ages=np.zeros(cfg.n_max, dtype=np.int64),
                missed_ticks=np.zeros(cfg.n_max, dtype=np.int64),
                source_capture_times_ns=source_times,
                reason="awaiting_lidar_and_odometry",
                channel="observation_only",
                cumulative_tracks_created=self._tracks_created,
                cumulative_tracks_lost=self._tracks_lost,
            )

        odom_parsed = parse_odometry_payload(odom_sample.payload)
        odom_pose = odom_parsed["pose_est_odom"]

        # 1. Predict existing Kalman tracks forward to t_ns.
        if self._last_update_ns is not None and t_ns > self._last_update_ns:
            dt = (t_ns - self._last_update_ns) / 1e9
            f_mat = np.array(
                [
                    [1.0, 0.0, dt, 0.0],
                    [0.0, 1.0, 0.0, dt],
                    [0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0],
                ],
                dtype=np.float64,
            )
            q_var = cfg.process_accel_sigma_mps2**2
            dt2 = dt * dt
            dt3 = dt2 * dt
            dt4 = dt2 * dt2
            q_mat = q_var * np.array(
                [
                    [0.25 * dt4, 0.0, 0.5 * dt3, 0.0],
                    [0.0, 0.25 * dt4, 0.0, 0.5 * dt3],
                    [0.5 * dt3, 0.0, dt2, 0.0],
                    [0.0, 0.5 * dt3, 0.0, dt2],
                ],
                dtype=np.float64,
            )
            for trk in self._tracks:
                trk.state = f_mat @ trk.state
                trk.cov = f_mat @ trk.cov @ f_mat.T + q_mat
                trk.age_ticks += 1

        # 2. Run LiDAR + Depth detection when a new LiDAR scan arrives (avoid duplicate updates).
        is_new_scan = (
            self._last_lidar_capture_ns is None
            or lidar_sample.capture_time_ns != self._last_lidar_capture_ns
        )
        num_dets = 0
        num_depth_conf = 0
        if is_new_scan:
            dets_base, num_depth_conf = _detect_humans_from_lidar_and_depth(
                lidar_sample, depth_sample, self._calibration, cfg
            )
            num_dets = len(dets_base)
            dets_odom = [
                robot_base_to_odom_xy(det, odom_pose) for det in dets_base
            ]
            matched, unmatched_t, unmatched_d = _assign_detections(
                self._tracks, dets_odom, gating_distance_m=cfg.gating_distance_m
            )

            h_mat = np.array(
                [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64
            )
            r_mat = (cfg.measurement_pos_sigma_m**2) * np.eye(2, dtype=np.float64)
            eye4 = np.eye(4, dtype=np.float64)

            for ti, di in matched:
                trk = self._tracks[ti]
                z = dets_odom[di]
                y_res = z - h_mat @ trk.state
                s_mat = h_mat @ trk.cov @ h_mat.T + r_mat
                k_gain = trk.cov @ h_mat.T @ np.linalg.inv(s_mat)
                trk.state = trk.state + k_gain @ y_res
                trk.cov = (eye4 - k_gain @ h_mat) @ trk.cov
                trk.hits += 1
                trk.missed_ticks = 0
                trk.visible_now = True
                if trk.hits >= cfg.min_confirm_hits:
                    trk.confirmed = True

            surviving: list[_KalmanTrack] = []
            unmatched_set = set(unmatched_t)
            for ti, trk in enumerate(self._tracks):
                if ti in unmatched_set:
                    trk.missed_ticks += 1
                    trk.visible_now = False
                    trk.state[2:] *= cfg.coast_velocity_decay
                    if not trk.confirmed and trk.missed_ticks >= 1:
                        continue
                    if trk.missed_ticks > cfg.max_missed_ticks:
                        self._tracks_lost += 1
                        continue
                surviving.append(trk)

            for di in unmatched_d:
                z = dets_odom[di]
                init_cov = np.diag([0.12**2, 0.12**2, 0.8**2, 0.8**2]).astype(np.float64)
                new_trk = _KalmanTrack(
                    track_id=self._next_track_id,
                    state=np.array([float(z[0]), float(z[1]), 0.0, 0.0], dtype=np.float64),
                    cov=init_cov,
                    hits=1,
                    age_ticks=1,
                    missed_ticks=0,
                    visible_now=True,
                    confirmed=(cfg.min_confirm_hits <= 1),
                )
                self._next_track_id += 1
                self._tracks_created += 1
                surviving.append(new_trk)

            self._tracks = surviving
            self._last_lidar_capture_ns = lidar_sample.capture_time_ns

        self._last_update_ns = t_ns

        # 3. Export confirmed tracks into P2.2 [Nmax, 6] array in declared frame.
        confirmed = sorted(
            (t for t in self._tracks if t.confirmed), key=lambda t: t.track_id
        )[: cfg.n_max]

        tracks_arr = np.zeros((cfg.n_max, 6), dtype=np.float64)
        valid_mask = np.zeros(cfg.n_max, dtype=bool)
        covs_arr = np.zeros((cfg.n_max, 4, 4), dtype=np.float64)
        ages_arr = np.zeros(cfg.n_max, dtype=np.int64)
        missed_arr = np.zeros(cfg.n_max, dtype=np.int64)

        oyaw = float(odom_pose[2])
        c, s = cos(oyaw), sin(oyaw)
        rot_odom_to_base = np.array([[c, s], [-s, c]], dtype=np.float64)
        rot4 = np.zeros((4, 4), dtype=np.float64)
        rot4[:2, :2] = rot_odom_to_base
        rot4[2:, 2:] = rot_odom_to_base

        for slot_idx, trk in enumerate(confirmed):
            if cfg.output_frame == ROBOT_BASE_FRAME:
                pos_out = odom_to_robot_base_xy(trk.state[:2], odom_pose)
                vel_out = rot_odom_to_base @ trk.state[2:]
                cov_out = rot4 @ trk.cov @ rot4.T
            else:
                pos_out = trk.state[:2]
                vel_out = trk.state[2:]
                cov_out = trk.cov

            tracks_arr[slot_idx] = (
                float(pos_out[0]),
                float(pos_out[1]),
                float(vel_out[0]),
                float(vel_out[1]),
                float(trk.track_id),
                1.0 if trk.visible_now else 0.0,
            )
            valid_mask[slot_idx] = True
            covs_arr[slot_idx] = cov_out
            ages_arr[slot_idx] = trk.age_ticks
            missed_arr[slot_idx] = trk.missed_ticks

        return HumanTracksOutput(
            status="valid",
            mode=cfg.mode,
            frame_id=cfg.output_frame,
            timestamp_ns=t_ns,
            n_max=cfg.n_max,
            tracks=tracks_arr,
            valid_mask=valid_mask,
            covariances=covs_arr,
            ages=ages_arr,
            missed_ticks=missed_arr,
            source_capture_times_ns=source_times,
            reason=None,
            channel="observation_only",
            num_raw_detections=num_dets,
            num_depth_confirmed=num_depth_conf,
            cumulative_tracks_created=self._tracks_created,
            cumulative_tracks_lost=self._tracks_lost,
        )
