"""Offline configuration-space and interaction checks in world XY, metres."""

from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import combinations, pairwise
from math import cos, dist, hypot, pi

from shapely.affinity import rotate, translate
from shapely.geometry import LineString, MultiPoint, Point, Polygon

from narrow_nav.core.types import Point2D

TOLERANCE_M = 1e-8
ARC_SEGMENTS = 16
BUFFER_GUARD_M = 0.001


@dataclass(frozen=True)
class Footprint:
    hull: Polygon
    runtime_guard_radius_m: float

    @classmethod
    def from_measurement(cls, data, guard_radius):
        hull = MultiPoint(data["vertices_xy_m"]).convex_hull
        if not isinstance(hull, Polygon) or not hull.contains(Point(0, 0)):
            raise ValueError("an actor collider envelope must enclose its root")
        return cls(hull, guard_radius)

    @property
    def radius_m(self):
        return max(
            self.runtime_guard_radius_m,
            *(hypot(x, y) for x, y in self.hull.exterior.coords),
        )

    def at(self, xy, yaw):
        return translate(rotate(self.hull, yaw, origin=(0, 0), use_radians=True), *xy)

    def sweep(self, start, goal, yaw):
        """Exact translation sweep of the convex outer hull at fixed yaw."""
        vertices = (
            *self.at(start, yaw).exterior.coords,
            *self.at(goal, yaw).exterior.coords,
        )
        return MultiPoint(vertices).convex_hull


def centre_space(walkable, radius_m):
    # The extra guard covers polygonization/simplification near compound corners.
    # Scenario preflight also checks every accepted segment against the original boundary.
    inset = (radius_m + BUFFER_GUARD_M) / cos(pi / (4 * ARC_SEGMENTS))
    return walkable.buffer(-inset, quad_segs=ARC_SEGMENTS)


def shortest_path(space, start, finish):
    """Euclidean shortest path in the polygonal centre-space approximation."""
    components = space.geoms if space.geom_type == "MultiPolygon" else (space,)
    endpoints = (Point(start), Point(finish))
    region = next(
        (p for p in components if all(p.contains(q) for q in endpoints)), None
    )
    if region is None:
        return None
    if start == finish:
        return (start,)
    if region.covers(LineString((start, finish))):
        return start, finish
    boundary = {
        tuple(xy)
        for ring in (region.exterior, *region.interiors)
        for xy in list(ring.coords)[:-1]
    }
    vertices = (start, finish, *sorted(boundary - {start, finish}))
    scores = {0: 0.0}
    predecessors = {}
    queue = [(dist(start, finish), 0, 0.0)]
    while queue:
        _, index, cost = heappop(queue)
        if scores[index] != cost:
            continue
        if index == 1:
            path = [finish]
            while index:
                index = predecessors[index]
                path.append(vertices[index])
            return tuple(reversed(path))
        for target, vertex in enumerate(vertices):
            if target == index:
                continue
            distance = cost + dist(vertices[index], vertex)
            if distance < scores.get(target, float("inf")) and region.covers(
                LineString((vertices[index], vertex))
            ):
                scores[target] = distance
                predecessors[target] = index
                heappush(queue, (distance + dist(vertex, finish), target, distance))
    return None


def survey_sections(walkable, name, along_axis, bounds, cross_center):
    """Measure connected sections on each interval between orthogonal wall vertices."""
    polygon = walkable.native_polygon()
    cuts = {bounds[0], bounds[1]}
    for ring in (polygon.exterior, *polygon.interiors):
        cuts.update(
            xy[along_axis]
            for xy in ring.coords
            if bounds[0] < xy[along_axis] < bounds[1]
        )
    cross_axis = 1 - along_axis
    cross_extent = polygon.bounds[cross_axis + 2] - polygon.bounds[cross_axis]
    measures = []
    for lower, upper in pairwise(sorted(cuts)):
        if upper - lower <= TOLERANCE_M:
            continue
        at = (lower + upper) / 2
        xy = (at, cross_center) if along_axis == 0 else (cross_center, at)
        cross = (0.0, 1.0) if along_axis == 0 else (1.0, 0.0)
        width = walkable.opening_width(
            Point2D(*xy), axis=cross, half_span_m=cross_extent
        )
        measures.append({"span_m": (lower, upper), "probe_xy_m": xy, "width_m": width})
    return {
        "id": name,
        "travel_axis": along_axis,
        "sections": measures,
        "min_width_m": min(item["width_m"] for item in measures),
    }


def timed_route(points, speed_mps, delay_s=0.0):
    time = delay_s
    samples = [(0.0, points[0])]
    if delay_s:
        samples.append((time, points[0]))
    for a, b in pairwise(points):
        time += dist(a, b) / speed_mps
        samples.append((time, b))
    return samples


def position_at(route, time):
    for (a, start), (b, finish) in pairwise(route):
        if time <= b:
            fraction = (time - a) / (b - a)
            return tuple(
                x + (y - x) * fraction for x, y in zip(start, finish, strict=True)
            )
    return route[-1][1]


def pair_clearance(routes, radii, jitter_m):
    """Minimum continuous pair slack with bounded spawn perturbation of each route."""
    minimum = float("inf")
    limiting = None
    for a, b in combinations(routes, 2):
        times = sorted({time for actor in (a, b) for time, _ in routes[actor]})
        for begin, end in pairwise(times):
            sa, sb = position_at(routes[a], begin), position_at(routes[b], begin)
            ea, eb = position_at(routes[a], end), position_at(routes[b], end)
            p = (sa[0] - sb[0], sa[1] - sb[1])
            v = (ea[0] - eb[0] - p[0], ea[1] - eb[1] - p[1])
            squared = v[0] ** 2 + v[1] ** 2
            f = (
                min(1.0, max(0.0, -(p[0] * v[0] + p[1] * v[1]) / squared))
                if squared
                else 0.0
            )
            slack = hypot(p[0] + f * v[0], p[1] + f * v[1]) - sum(
                radii[actor] + jitter_m[actor] for actor in (a, b)
            )
            if slack < minimum:
                minimum, limiting = (
                    slack,
                    {"actors": (a, b), "time_s": begin + f * (end - begin)},
                )
    return minimum, limiting


def centreline_order_proof(routes, footprints):
    """Sign change of the longitudinal order implies intersection on one common line."""
    (a, b) = routes
    starts = [a[0], b[0]]
    goals = [a[-1], b[-1]]
    start_order = starts[0][0] - starts[1][0]
    goal_order = goals[0][0] - goals[1][0]
    if (
        all(point[1] == a[0][1] for route in routes for point in route)
        and start_order * goal_order < 0
        and all(foot.hull.contains(Point(0, 0)) for foot in footprints)
    ):
        return {
            "method": "longitudinal_order_sign_change",
            "axis": "world_x",
            "fixed_y_m": a[0][1],
            "start_order_m": start_order,
            "goal_order_m": goal_order,
            "scope": "Both centres must stay on the fixed line until both reach their opposite goals.",
        }
    return None
