"""Static-map reference path construction and local window extraction in ``odom``.

Built ONCE at mission initialization from allowed static environment geometry
(walls/floors only — never dynamic humans or live GT poses), transformed into the
episode ``odom`` frame via the mission reset pose, and strictly preserving
``allow_pocket_search=False`` (direct shortest navigable path, no passing-bay detour).
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, replace
from itertools import pairwise
from math import atan2, cos, hypot, sin

import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union

from narrow_nav.core.types import Pose2D
from narrow_nav.dataset.geometry import centre_space, shortest_path
from narrow_nav.perception.calibration import world_goal_to_odom_goal
from narrow_nav.simulation.world_geometry import WorldCollision


@dataclass(frozen=True, slots=True)
class ReferencePathOdom:
    """Densified static global reference path expressed in the episode ``odom`` frame."""

    waypoints: np.ndarray  # (N, 3): [x_odom, y_odom, tangent_yaw_odom]
    cumulative_s_m: np.ndarray  # (N,) arc length along path from start
    source: str  # "static_map_shortest_path" | "direct_mission_goal_line"

    @property
    def goal_xy(self) -> tuple[float, float]:
        return (float(self.waypoints[-1, 0]), float(self.waypoints[-1, 1]))

    @property
    def total_length_m(self) -> float:
        return float(self.cumulative_s_m[-1])


def _densify_polyline(
    vertices_xy: Sequence[tuple[float, float]],
    *,
    spacing_m: float,
) -> tuple[np.ndarray, np.ndarray]:
    if len(vertices_xy) == 0:
        raise ValueError("reference path cannot be empty")
    if len(vertices_xy) == 1:
        pt = np.array([[float(vertices_xy[0][0]), float(vertices_xy[0][1]), 0.0]])
        return pt, np.array([0.0], dtype=np.float64)

    pts: list[tuple[float, float]] = [
        (float(vertices_xy[0][0]), float(vertices_xy[0][1]))
    ]
    for p0, p1 in pairwise(vertices_xy):
        x0, y0 = float(p0[0]), float(p0[1])
        x1, y1 = float(p1[0]), float(p1[1])
        seg_len = hypot(x1 - x0, y1 - y0)
        if seg_len <= 1e-9:
            continue
        n_sub = max(1, round(seg_len / max(spacing_m, 0.02)))
        for k in range(1, n_sub + 1):
            frac = k / n_sub
            pts.append((x0 + frac * (x1 - x0), y0 + frac * (y1 - y0)))

    xy = np.asarray(pts, dtype=np.float64)
    n = len(xy)
    yaws = np.zeros(n, dtype=np.float64)
    s_arr = np.zeros(n, dtype=np.float64)
    for i in range(n - 1):
        dx = xy[i + 1, 0] - xy[i, 0]
        dy = xy[i + 1, 1] - xy[i, 1]
        yaws[i] = atan2(dy, dx)
        s_arr[i + 1] = s_arr[i] + hypot(dx, dy)
    yaws[-1] = yaws[-2] if n >= 2 else 0.0
    return np.column_stack((xy, yaws)), s_arr


def build_static_reference_path_odom(
    *,
    mission_initial_pose_world: Pose2D | tuple[float, float, float],
    mission_goal_world_xy: tuple[float, float],
    static_collision: WorldCollision | None = None,
    robot_clearance_radius_m: float = 0.24,
    waypoint_spacing_m: float = 0.15,
    explicit_waypoints_world: Sequence[tuple[float, float]] | None = None,
) -> ReferencePathOdom:
    """Compute direct static reference path once at reset and express it in ``odom``."""
    if isinstance(mission_initial_pose_world, Pose2D):
        x0, y0, yaw0 = (
            mission_initial_pose_world.x,
            mission_initial_pose_world.y,
            mission_initial_pose_world.yaw,
        )
    else:
        x0, y0, yaw0 = (
            float(mission_initial_pose_world[0]),
            float(mission_initial_pose_world[1]),
            float(mission_initial_pose_world[2]),
        )
    gx, gy = float(mission_goal_world_xy[0]), float(mission_goal_world_xy[1])

    verts_world: list[tuple[float, float]] | None = None
    source = "direct_mission_goal_line"

    if explicit_waypoints_world is not None and len(explicit_waypoints_world) >= 2:
        verts_world = [(float(px), float(py)) for px, py in explicit_waypoints_world]
        source = "explicit_static_waypoints"
    elif static_collision is not None:
        col = static_collision
        if not col.wall_ids and col.walls:
            col = replace(col, wall_ids=tuple(f"wall_{i}" for i in range(len(col.walls))))
        pw = col.planar_world()
        floor_poly = unary_union(
            [Polygon([(p.x, p.y) for p in ring]) for ring in pw.floors]
        )
        solid_polys = [
            Polygon([(p.x, p.y) for p in ring])
            for solid in pw.solids
            for ring in solid.polygons
        ]
        walkable = (
            floor_poly.difference(unary_union(solid_polys))
            if solid_polys
            else floor_poly
        )
        # Try requested clearance first, then relax smoothly to nominal robot radius if tight doorway.
        for rad in (robot_clearance_radius_m, max(0.18, robot_clearance_radius_m - 0.04)):
            cspace = centre_space(walkable, rad)
            if not cspace.is_empty:
                sp = shortest_path(cspace, (x0, y0), (gx, gy))
                if sp is not None and len(sp) >= 2:
                    verts_world = [(float(px), float(py)) for px, py in sp]
                    source = "static_map_shortest_path"
                    break

    if verts_world is None:
        verts_world = [(x0, y0), (gx, gy)]

    # Transform static world waypoints into initial episode odom frame (reset pose = [0, 0, 0]).
    c, s = cos(yaw0), sin(yaw0)
    verts_odom = [
        (c * (px - x0) + s * (py - y0), -s * (px - x0) + c * (py - y0))
        for px, py in verts_world
    ]
    # Ensure terminal point matches exact world_goal_to_odom_goal.
    verts_odom[-1] = world_goal_to_odom_goal((x0, y0, yaw0), (gx, gy))
    waypoints, cum_s = _densify_polyline(verts_odom, spacing_m=waypoint_spacing_m)
    return ReferencePathOdom(waypoints=waypoints, cumulative_s_m=cum_s, source=source)


def extract_local_reference(
    path: ReferencePathOdom,
    odom_pose: tuple[float, float, float] | np.ndarray,
    *,
    num_points: int = 16,
    lookahead_distance_m: float = 1.40,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Extract ``(local_reference_path [L, 3], local_goal [3], remaining_dist_m)`` in ``odom``."""
    rx, ry = float(odom_pose[0]), float(odom_pose[1])
    xy = path.waypoints[:, :2]
    dists = np.hypot(xy[:, 0] - rx, xy[:, 1] - ry)
    nearest_idx = int(np.argmin(dists))
    s_here = float(path.cumulative_s_m[nearest_idx])
    s_total = path.total_length_m
    remaining = max(0.0, s_total - s_here)

    s_goal = min(s_total, s_here + lookahead_distance_m)
    s_samples = np.linspace(s_here, s_goal, num_points)
    xs = np.interp(s_samples, path.cumulative_s_m, path.waypoints[:, 0])
    ys = np.interp(s_samples, path.cumulative_s_m, path.waypoints[:, 1])

    yaws = np.zeros(num_points, dtype=np.float64)
    for i in range(num_points - 1):
        dx = xs[i + 1] - xs[i]
        dy = ys[i + 1] - ys[i]
        if hypot(dx, dy) > 1e-6:
            yaws[i] = atan2(dy, dx)
        else:
            yaws[i] = float(path.waypoints[-1, 2])
    yaws[-1] = yaws[-2] if num_points >= 2 else float(path.waypoints[-1, 2])

    local_path = np.column_stack((xs, ys, yaws))
    local_goal = local_path[-1].copy()
    return local_path, local_goal, remaining
