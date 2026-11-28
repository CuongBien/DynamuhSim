"""Observable local costmap built strictly from ``PolicyObservationView``.

Never consumes ``GroundTruthState``, clean sensor frames, or static wall oracle
colliders. Uses only causal onboard LiDAR, optional onboard Depth, and optional
onboard sensor-only human tracks.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import ceil, exp
from typing import Any

import numpy as np

from narrow_nav.core.types import ROBOT_BASE_FRAME
from narrow_nav.perception.calibration import (
    SensorCalibrationBundle,
    depth_pixel_to_robot_base,
    lidar_scan_to_robot_base_xy,
)
from narrow_nav.perception.policy_view import PolicyObservationView
from narrow_nav.simulation.depth_config import DEPTH_SENSOR_ID
from narrow_nav.simulation.lidar_config import LIDAR_SENSOR_ID

from .config import MPPIBaselineConfig


@dataclass(frozen=True, slots=True)
class LocalCostmap:
    """Robot-centered 2D costmap in ``robot_base`` (+X axis 0, +Y axis 1)."""

    grid: np.ndarray  # (Hmap, Wmap) float32 in [0.0, 1.0]
    lethal_mask: np.ndarray  # (Hmap, Wmap) bool
    resolution_m: float
    origin_local_m: tuple[float, float]
    frame_id: str
    timestamp_ns: int
    source_sensors: tuple[str, ...]
    obstacle_point_count: int

    def metadata_dict(self) -> dict[str, Any]:
        return {
            "shape": [int(self.grid.shape[0]), int(self.grid.shape[1])],
            "resolution_m": float(self.resolution_m),
            "origin_local_m": [float(self.origin_local_m[0]), float(self.origin_local_m[1])],
            "axes": ["x_forward_m", "y_left_m"],
            "frame_id": self.frame_id,
            "timestamp_ns": int(self.timestamp_ns),
            "source_sensors": list(self.source_sensors),
            "obstacle_point_count": int(self.obstacle_point_count),
            "channel": "policy_observation_only",
        }


def _inflation_kernel(
    resolution_m: float,
    hard_radius_m: float,
    soft_radius_m: float,
    decay_m: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Precompute relative cell offsets ``(dx, dy)`` and cost/lethal stamps."""
    max_cells = ceil(soft_radius_m / resolution_m)
    offsets_x: list[int] = []
    offsets_y: list[int] = []
    costs: list[float] = []
    lethals: list[bool] = []
    for dx in range(-max_cells, max_cells + 1):
        for dy in range(-max_cells, max_cells + 1):
            dist = float(np.hypot(dx * resolution_m, dy * resolution_m))
            if dist > soft_radius_m + 1e-9:
                continue
            offsets_x.append(dx)
            offsets_y.append(dy)
            if dist <= hard_radius_m + 1e-9:
                costs.append(1.0)
                lethals.append(True)
            else:
                costs.append(float(0.95 * exp(-(dist - hard_radius_m) / max(decay_m, 1e-3))))
                lethals.append(False)
    return (
        np.asarray(offsets_x, dtype=np.intp),
        np.asarray(offsets_y, dtype=np.intp),
        np.asarray(costs, dtype=np.float32),
        np.asarray(lethals, dtype=bool),
    )


class LocalCostmapBuilder:
    """Fast vectorized builder for robot-centric observable local costmaps."""

    def __init__(self, config: MPPIBaselineConfig) -> None:
        self._cfg = config
        self._ox, self._oy, self._k_cost, self._k_lethal = _inflation_kernel(
            config.costmap_resolution_m,
            config.hard_obstacle_radius_m,
            config.soft_inflation_radius_m,
            config.soft_cost_decay_m,
        )
        # Precompute compact disk stamp for tracked human bodies if enabled.
        h_hard = config.robot_radius_m + config.human_radius_m + config.inflation_margin_m
        h_soft = h_hard + 0.30
        self._h_ox, self._h_oy, self._h_cost, self._h_lethal = _inflation_kernel(
            config.costmap_resolution_m,
            h_hard,
            h_soft,
            0.18,
        )

    def build(
        self,
        view: PolicyObservationView,
        calibration: SensorCalibrationBundle,
    ) -> LocalCostmap:
        """Build a local costmap strictly from causal onboard sensor observations."""
        cfg = self._cfg
        h_cells = cfg.costmap_grid_height
        w_cells = cfg.costmap_grid_width
        res = cfg.costmap_resolution_m
        origin_x = -0.5 * h_cells * res
        origin_y = -0.5 * w_cells * res

        grid = np.zeros((h_cells, w_cells), dtype=np.float32)
        lethal = np.zeros((h_cells, w_cells), dtype=bool)
        sources: list[str] = []
        pts_list: list[np.ndarray] = []

        # 1. Onboard 2D LiDAR hits.
        lidar_sample = (
            view.sample(LIDAR_SENSOR_ID)
            if any(s.sensor_id == LIDAR_SENSOR_ID for s in view.sensors)
            else None
        )
        if (
            lidar_sample is not None
            and lidar_sample.payload is not None
            and calibration.lidar_config is not None
        ):
            ranges = np.asarray(lidar_sample.payload.values, dtype=np.float64)
            valid = (
                np.asarray(lidar_sample.payload.valid_mask, dtype=bool)
                if lidar_sample.payload.valid_mask is not None
                else None
            )
            pts_xy, mask = lidar_scan_to_robot_base_xy(ranges, valid, calibration)
            # Ignore near-max-range no-hit boundary hits if any.
            max_r = calibration.lidar_config.max_range_m
            hit_mask = mask & (ranges < max_r - 0.05)
            if np.any(hit_mask):
                pts_list.append(pts_xy[hit_mask])
            sources.append(LIDAR_SENSOR_ID)

        # 2. Optional onboard Depth obstacle projection (catches obstacles outside LiDAR plane).
        depth_sample = (
            view.sample(DEPTH_SENSOR_ID)
            if cfg.use_depth_obstacles
            and any(s.sensor_id == DEPTH_SENSOR_ID for s in view.sensors)
            else None
        )
        if (
            depth_sample is not None
            and depth_sample.payload is not None
            and calibration.depth_calibration is not None
        ):
            dh, dw = depth_sample.payload.shape
            d_img = np.asarray(depth_sample.payload.values, dtype=np.float64).reshape(dh, dw)
            d_valid = (
                np.asarray(depth_sample.payload.valid_mask, dtype=bool).reshape(dh, dw)
                if depth_sample.payload.valid_mask is not None
                else (d_img >= calibration.depth_min_range_m)
            )
            stride = max(1, cfg.depth_stride)
            vs = np.arange(0, dh, stride)
            us = np.arange(0, dw, stride)
            sub_d = d_img[np.ix_(vs, us)]
            sub_v = d_valid[np.ix_(vs, us)] & (sub_d <= 3.5)
            if np.any(sub_v):
                ri, ci = np.nonzero(sub_v)
                u_arr = us[ci].astype(np.float64)
                v_arr = vs[ri].astype(np.float64)
                z_arr = sub_d[ri, ci]
                pts_3d = depth_pixel_to_robot_base(u_arr, v_arr, z_arr, calibration)
                obs_mask = (
                    (pts_3d[:, 2] >= cfg.depth_z_min_m)
                    & (pts_3d[:, 2] <= cfg.depth_z_max_m)
                )
                if np.any(obs_mask):
                    pts_list.append(pts_3d[obs_mask, :2])
            sources.append(DEPTH_SENSOR_ID)

        total_points = 0
        if pts_list:
            all_pts = np.vstack(pts_list)
            total_points = len(all_pts)
            ix = np.floor((all_pts[:, 0] - origin_x) / res).astype(np.intp)
            iy = np.floor((all_pts[:, 1] - origin_y) / res).astype(np.intp)
            in_bounds = (ix >= 0) & (ix < h_cells) & (iy >= 0) & (iy < w_cells)
            if np.any(in_bounds):
                occ = np.zeros((h_cells, w_cells), dtype=bool)
                occ[ix[in_bounds], iy[in_bounds]] = True
                ox_pts, oy_pts = np.nonzero(occ)
                # Stamp precomputed inflation kernel across unique occupied cells.
                gx = ox_pts[:, None] + self._ox[None, :]
                gy = oy_pts[:, None] + self._oy[None, :]
                valid_g = (gx >= 0) & (gx < h_cells) & (gy >= 0) & (gy < w_cells)
                flat_x = gx[valid_g]
                flat_y = gy[valid_g]
                flat_cost = np.broadcast_to(self._k_cost[None, :], gx.shape)[valid_g]
                flat_lethal = np.broadcast_to(self._k_lethal[None, :], gx.shape)[valid_g]
                np.maximum.at(grid, (flat_x, flat_y), flat_cost)
                lethal[flat_x[flat_lethal], flat_y[flat_lethal]] = True

        # 3. Optional tracked onboard humans (current position inflation in costmap).
        if (
            cfg.use_tracked_humans
            and view.human_tracks.status == "valid"
            and view.human_tracks.frame_id == ROBOT_BASE_FRAME
        ):
            active = np.flatnonzero(view.human_tracks.valid_mask)
            if len(active) > 0:
                sources.append("human_tracks")
                for slot_idx in active:
                    hx = float(view.human_tracks.tracks[slot_idx, 0])
                    hy = float(view.human_tracks.tracks[slot_idx, 1])
                    cx = int(np.floor((hx - origin_x) / res))
                    cy = int(np.floor((hy - origin_y) / res))
                    gx = cx + self._h_ox
                    gy = cy + self._h_oy
                    valid_g = (gx >= 0) & (gx < h_cells) & (gy >= 0) & (gy < w_cells)
                    if np.any(valid_g):
                        fx, fy = gx[valid_g], gy[valid_g]
                        np.maximum.at(grid, (fx, fy), self._h_cost[valid_g])
                        lethal[fx[self._h_lethal[valid_g]], fy[self._h_lethal[valid_g]]] = True

        return LocalCostmap(
            grid=grid,
            lethal_mask=lethal,
            resolution_m=res,
            origin_local_m=(origin_x, origin_y),
            frame_id=ROBOT_BASE_FRAME,
            timestamp_ns=view.query_time_ns,
            source_sensors=tuple(sources),
            obstacle_point_count=total_points,
        )


def sample_costmap_points(
    costmap: LocalCostmap,
    points_base_xy: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Vectorized lookup of ``(cost, is_lethal)`` for ``(..., 2)`` points in ``robot_base``."""
    pts = np.asarray(points_base_xy, dtype=np.float64)
    shape_prefix = pts.shape[:-1]
    flat = pts.reshape(-1, 2)
    h_cells, w_cells = costmap.grid.shape
    ox, oy = costmap.origin_local_m
    res = costmap.resolution_m

    ix = np.floor((flat[:, 0] - ox) / res).astype(np.intp)
    iy = np.floor((flat[:, 1] - oy) / res).astype(np.intp)
    in_bounds = (ix >= 0) & (ix < h_cells) & (iy >= 0) & (iy < w_cells)

    costs = np.zeros(len(flat), dtype=np.float64)
    lethals = np.zeros(len(flat), dtype=bool)
    if np.any(in_bounds):
        ib_x = ix[in_bounds]
        ib_y = iy[in_bounds]
        costs[in_bounds] = costmap.grid[ib_x, ib_y]
        lethals[in_bounds] = costmap.lethal_mask[ib_x, ib_y]
    return costs.reshape(shape_prefix), lethals.reshape(shape_prefix)
