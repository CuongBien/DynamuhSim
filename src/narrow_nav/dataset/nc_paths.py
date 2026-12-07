"""Reference paths of the non-cooperative control (researcher decision 2026-12-07, A2).

A scripted_noncoop human walks the wall-avoiding reference path of its case at its fixed
backend speed and never reacts to the robot. The path is the Euclidean shortest path (the
09.01 visibility-graph A*, ``geometry.shortest_path``) from the human's spawn to its goal in
the free space shrunk by the D13-A lane distance ``r + margin + 0.001``.

* Straight case: when the shrunk space covers the segment spawn -> goal, the path is that
  segment and the backend keeps the version 1 motion bit for bit (no path is stored).
* Bent case (BC, OS pillars): the intermediate vertices are pushed ``CHORD_ALLOWANCE_M`` further
  from the nearest wall. The human moves on chords of one 100 ms tick (``v dt``) between points
  of the path, and a chord through a bend cuts it by its sagitta (2.3 mm for 0.8 m/s around a
  0.36 m arc); the allowance keeps the body outside ``r + margin`` of every wall.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import nearest_points

from .geometry import shortest_path

PATH_VERSION = "nc_reference_path_v1"
# Spawns and goals sit exactly on the lane boundary in several cases (min wall distance =
# lane): the search space is grown by this much so they count as inside.
ENDPOINT_EPS_M = 1e-6
# Extra distance of every intermediate vertex from the walls (see module docstring).
CHORD_ALLOWANCE_M = 0.005
QUAD_SEGS = 32


def chord_sagitta_m(radius_m: float, chord_m: float) -> float:
    half = min(chord_m / 2.0, radius_m)
    return radius_m - math.sqrt(radius_m**2 - half**2)


def _push(polygon: Polygon, xy: tuple[float, float], distance_m: float) -> tuple[float, float]:
    """Move ``xy`` away from its nearest wall point until it is ``distance_m`` from it."""
    point = Point(xy)
    wall = nearest_points(polygon.boundary, point)[0]
    gap = wall.distance(point)
    if gap >= distance_m or gap <= 0.0:
        return xy
    ux, uy = (xy[0] - wall.x) / gap, (xy[1] - wall.y) / gap
    return (wall.x + ux * distance_m, wall.y + uy * distance_m)


def wall_clearance_m(polygon: Polygon, path: Sequence[Sequence[float]]) -> float:
    """Smallest distance from the polyline to a wall or pillar (negative when it leaves)."""
    line = LineString([tuple(p[:2]) for p in path]) if len(path) > 1 else Point(path[0][:2])
    if not polygon.covers(line):
        return -line.difference(polygon).length
    return float(polygon.boundary.distance(line))


def noncooperative_reference_path(
    polygon: Polygon,
    start: Sequence[float],
    goal: Sequence[float],
    *,
    lane_m: float,
    speed_mps: float,
    dt_s: float,
) -> dict[str, Any]:
    """Reference path of one NC human; ``path_xy_m`` is None when the shrunk space does not
    connect spawn and goal."""
    s, g = (float(start[0]), float(start[1])), (float(goal[0]), float(goal[1]))
    space = polygon.buffer(-(lane_m - ENDPOINT_EPS_M), quad_segs=QUAD_SEGS)
    out: dict[str, Any] = {
        "version": PATH_VERSION,
        "lane_m": lane_m,
        "chord_allowance_m": CHORD_ALLOWANCE_M,
        "chord_sagitta_m": chord_sagitta_m(lane_m + CHORD_ALLOWANCE_M, speed_mps * dt_s),
    }
    if space.covers(LineString([s, g])):
        out.update(straight=True, path_xy_m=[list(s), list(g)])
    else:
        raw = shortest_path(space, s, g)
        if raw is None:
            out.update(straight=False, path_xy_m=None, reason="no_path_in_lane_space")
            return out
        pushed = [s, *(_push(polygon, tuple(p), lane_m + CHORD_ALLOWANCE_M) for p in raw[1:-1]), g]
        # Drop vertices the push made coincide, keep the original if the push left the space.
        path = [pushed[0]]
        for p in pushed[1:]:
            if math.dist(p, path[-1]) > 1e-9:
                path.append(p)
        if not space.covers(LineString(path)):
            path, out["push"] = [tuple(p) for p in raw], "skipped_left_lane_space"
        out.update(straight=False, path_xy_m=[[float(x), float(y)] for x, y in path])
    out["min_wall_clearance_m"] = wall_clearance_m(polygon, out["path_xy_m"])
    out["length_m"] = float(LineString(out["path_xy_m"]).length)
    return out
