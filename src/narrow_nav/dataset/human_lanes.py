"""D13-PROD lane rule: human endpoints keep the inflated-wall clearance.

A human whose spawn, jittered spawn, waypoint or goal lies closer to a wall than
``radius + wall_margin`` starts or ends inside the obstacle that the wall margin inflates
(ORCA cannot push an agent out of it, and the articulated arms touch the wall). The catalog
compiler, the plan builder and the episode loader all reject such a case.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Iterable, Mapping
from typing import Any

from shapely.geometry import Point, Polygon

# Geometry noise allowed on the required distance; far below any physical quantity.
LANE_TOLERANCE_M = 1e-9


def free_space_polygon(record: Mapping[str, Any]) -> Polygon:
    """The catalog's ``free_space_polygon_world_m`` (exterior plus holes) as a polygon."""
    return Polygon(record["exterior"], record.get("holes", ()))


def wall_distance(polygon: Polygon, x: float, y: float) -> float:
    """Distance from a point to the nearest wall; negative outside the free space."""
    point = Point(x, y)
    distance = polygon.boundary.distance(point)
    return distance if polygon.contains(point) else -distance


def case_human_endpoints(case: Mapping[str, Any]) -> list[tuple[str, str, float, float]]:
    """(human, label, x, y) for every human spawn, both spawn-jitter extremes and goal."""
    out = []
    jitter = case.get("spawn_jitter_m", {})
    directions = case.get("spawn_jitter_direction", {})
    for actor_id, actor in case["actors"].items():
        if actor_id == "robot":
            continue
        x, y = actor["pose_world_m_rad"][:2]
        out.append((actor_id, "spawn", x, y))
        amount = float(jitter.get(actor_id, 0.0))
        if amount:
            dx, dy = directions[actor_id]
            out.append((actor_id, "spawn_jitter_max", x + dx * amount, y + dy * amount))
            out.append((actor_id, "spawn_jitter_min", x - dx * amount, y - dy * amount))
        gx, gy = actor["goal_world_m"][:2]
        out.append((actor_id, "goal", gx, gy))
    return out


def check_human_endpoints(
    polygon: Polygon,
    endpoints: Iterable[tuple[str, str, float, float]],
    required_m: float,
    *,
    label: str,
) -> float:
    """Return the smallest endpoint wall distance; raise if any is below ``required_m``."""
    worst = float("inf")
    offenders = []
    for actor_id, kind, x, y in endpoints:
        distance = wall_distance(polygon, x, y)
        worst = min(worst, distance)
        if distance < required_m - LANE_TOLERANCE_M:
            offenders.append(f"{actor_id} {kind} ({x:.4f}, {y:.4f}) at {distance:.4f} m")
    if offenders:
        raise ValueError(
            f"{label}: human endpoints inside the inflated walls (need >= {required_m:.5f} m): "
            + "; ".join(offenders)
        )
    return worst


# Two routes count as (anti)parallel when their directions are within ~8 degrees.
_PARALLEL_COS = 0.99


def _route(actor: Mapping[str, Any]) -> tuple[tuple[float, float], tuple[float, float]]:
    x, y = actor["pose_world_m_rad"][:2]
    gx, gy = actor["goal_world_m"][:2]
    length = math.hypot(gx - x, gy - y)
    if length <= 0:
        raise ValueError("human route has zero length")
    return (x, y), ((gx - x) / length, (gy - y) / length)


def check_human_flow(case: Mapping[str, Any], rule: Mapping[str, Any]) -> None:
    """D13 flow rule (2026-12-06) for cases with two or more humans.

    * No pair walks in opposite directions on lanes closer than ``s_pair_m``.
    * In ``co_directional_narrow`` cases, every same-direction pair on lanes closer than
      ``s_pair_m`` is staggered along the travel direction by at least ``min_spawn_gap_m``,
      including the worst case of the spawn jitter.
    """
    humans = sorted(
        (actor_id, actor) for actor_id, actor in case["actors"].items() if actor_id != "robot"
    )
    jitter = case.get("spawn_jitter_m", {})
    s_pair = float(rule["s_pair_m"])
    errors = []
    for (id_a, a), (id_b, b) in itertools.combinations(humans, 2):
        (pa, da), (pb, db) = _route(a), _route(b)
        dot = da[0] * db[0] + da[1] * db[1]
        if abs(dot) < _PARALLEL_COS:
            continue  # crossing routes: not a lane pair
        lane_gap = abs(da[0] * (pb[1] - pa[1]) - da[1] * (pb[0] - pa[0]))
        if lane_gap >= s_pair - LANE_TOLERANCE_M:
            continue
        if dot < 0:
            errors.append(f"{id_a}/{id_b} counter-flow on lanes {lane_gap:.3f} m apart")
        elif rule["flow_mode"] == "co_directional_narrow":
            along = abs(da[0] * (pb[0] - pa[0]) + da[1] * (pb[1] - pa[1]))
            worst = along - float(jitter.get(id_a, 0.0)) - float(jitter.get(id_b, 0.0))
            if worst < float(rule["min_spawn_gap_m"]) - LANE_TOLERANCE_M:
                errors.append(f"{id_a}/{id_b} spawn gap {worst:.3f} m after jitter")
    if errors:
        raise ValueError(
            f"{case['case_id']}: flow rule (S_pair {s_pair:.5f} m) broken: " + "; ".join(errors)
        )


def validate_catalog_human_lanes(catalog: Mapping[str, Any]) -> None:
    """Reject a catalog (and so its plans) whose human endpoints break the lane rule.

    Applies when the catalog was compiled under an articulated-human profile; every case then
    carries ``human_lane_rule`` and is rechecked against the stored free-space polygon.
    """
    if not catalog.get("profile", {}).get("human_articulation_profile"):
        return
    layouts = catalog["geometry_by_layout_id"]
    for case in catalog["cases"]:
        rule = case.get("human_lane_rule")
        if rule is None:
            raise ValueError(f"{case['case_id']}: missing human_lane_rule")
        polygon = free_space_polygon(layouts[case["layout_id"]]["free_space_polygon_world_m"])
        check_human_endpoints(
            polygon,
            case_human_endpoints(case),
            float(rule["required_min_wall_distance_m"]),
            label=case["case_id"],
        )
        flow = case.get("human_flow_rule")
        if catalog["profile"].get("human_flow_rule") is not None:
            if flow is None:
                raise ValueError(f"{case['case_id']}: missing human_flow_rule")
            check_human_flow(case, flow)
