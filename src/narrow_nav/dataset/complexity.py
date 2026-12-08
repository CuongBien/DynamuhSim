"""Pre-collection complexity tag of every catalog case (researcher decision 2026-12-07 PM).

Computed from the scenario description only (geometry, robot reference path, nominal human
trajectories), before any episode runs. A REPORT / stratified-evaluation tag: it never selects
or excludes a case.

Factors:

* (a) ``path_length_m``: length of the robot's static reference path (09.01 shortest path);
* (b) ``turns_over_threshold``: heading changes above 40 deg on that path, after a 0.05 m
  Douglas-Peucker simplification (an arc around a corner counts once);
* (c) ``humans_near_path``: humans whose nominal trajectory (authored route and schedule, the
  E2 witness hypothesis) comes within 3 m of the robot at the same time, the robot moving along
  its reference path at the D14 reference speed (closest approach in time);
* (d) ``mean_free_width_m``: mean, over points every 0.05 m along the reference path, of twice
  the distance to the nearest wall or pillar.

Each factor is cut into three groups at its 1/3 and 2/3 quantiles over the catalog (score
0/1/2, harder = longer path, more turns, more humans, narrower width); the four scores add up
to ``complexity_score`` (0-8), cut again at its 1/3 and 2/3 quantiles into ``complexity_tier``
easy / medium / hard. Catalog v1 derives the cut points and its MANIFEST freezes them; later
catalogs take them from ``d_env.complexity.thresholds``.
"""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Mapping, Sequence
from typing import Any

import numpy as np
from shapely import distance as sh_distance
from shapely import points as sh_points
from shapely.geometry import LineString, Point

FACTORS = ("path_length_m", "turns_over_threshold", "humans_near_path", "mean_free_width_m")
# +1: larger is harder; -1: smaller is harder.
DIRECTION = {"path_length_m": 1, "turns_over_threshold": 1, "humans_near_path": 1, "mean_free_width_m": -1}
TIERS = ("easy", "medium", "hard")


def turns_over(path: Sequence[Sequence[float]], *, threshold_deg: float, simplify_m: float) -> int:
    line = LineString([tuple(p[:2]) for p in path]).simplify(simplify_m, preserve_topology=False)
    pts = np.asarray(line.coords)
    turns = 0
    for k in range(1, len(pts) - 1):
        a, b = pts[k] - pts[k - 1], pts[k + 1] - pts[k]
        na, nb = math.hypot(*a), math.hypot(*b)
        if na <= 1e-9 or nb <= 1e-9:
            continue
        cosang = max(-1.0, min(1.0, float(a @ b) / (na * nb)))
        if math.degrees(math.acos(cosang)) > threshold_deg + 1e-9:
            turns += 1
    return turns


def robot_nominal_track(path: Sequence[Sequence[float]], speed_mps: float, times_s: np.ndarray) -> np.ndarray:
    """Robot centre along its reference path at constant speed, held at the goal."""
    line = LineString([tuple(p[:2]) for p in path])
    s = np.minimum(times_s * speed_mps, line.length)
    return np.asarray([line.interpolate(float(v)).coords[0] for v in s])


def mean_free_width(polygon, path: Sequence[Sequence[float]], step_m: float) -> float:
    line = LineString([tuple(p[:2]) for p in path])
    n = max(2, math.ceil(line.length / step_m) + 1)
    samples = [line.interpolate(line.length * k / (n - 1)).coords[0] for k in range(n)]
    return float(np.mean(2.0 * sh_distance(polygon.boundary, sh_points(samples))))


def case_factors(case: Mapping[str, Any], polygon, env, settings: Mapping[str, Any], *,
                 witness_factors: bool = False) -> dict[str, float]:
    from .solvability import TRACK_DT_S, _rollout, case_problem

    rules = settings["d_env"]["complexity"]
    path = case["actor_route_checks"]["robot"]["static_shortest_path_xy_m"]
    problem, _ = case_problem(case, polygon, env, mode="nominal")
    near = 0
    for body in problem.humans:
        times = np.arange(len(body.track)) * TRACK_DT_S
        robot = robot_nominal_track(path, float(settings["timeout_reference_speed_mps"]), times)
        if float(np.min(np.hypot(*(robot - body.track).T))) <= float(rules["near_human_radius_m"]) + 1e-9:
            near += 1
    path_length = float(case["actor_route_checks"]["robot"]["static_shortest_path_m"])
    if witness_factors:
        actions = case["solvability"]["nominal"]["witness"]["actions_vx_vy_omega"]
        witness = LineString([(x, y) for _, x, y in _rollout(problem, actions, 10)])
        if props := case.get("static_human_proxies"):
            reference = LineString(path)
            near += sum(
                reference.distance(Point(p["pose_world_m_rad"][:2])) <= rules["near_human_radius_m"]
                for p in props
            )
        return {
            "path_length_m": path_length,
            "humans_near_path": near,
            "min_clearance_m": 2.0 * witness.distance(polygon.boundary),
            "tortuosity": path_length / math.dist(problem.start_xy, problem.goal_xy),
        }
    return {
        "path_length_m": path_length,
        "turns_over_threshold": turns_over(
            path, threshold_deg=float(rules["turn_threshold_deg"]), simplify_m=float(rules["path_simplify_m"])
        ),
        "humans_near_path": near,
        "mean_free_width_m": mean_free_width(polygon, path, float(rules["width_sample_step_m"])),
    }


def cut_points(values: Sequence[float]) -> list[float]:
    q1, q2 = np.quantile(np.asarray(values, dtype=np.float64), [1.0 / 3.0, 2.0 / 3.0])
    return [float(q1), float(q2)]


def group(value: float, cuts: Sequence[float]) -> int:
    """0 / 1 / 2 for value <= q1 / <= q2 / above."""
    return 0 if value <= cuts[0] + 1e-12 else 1 if value <= cuts[1] + 1e-12 else 2


def assign(cases: list[dict[str, Any]], factors: Mapping[str, Mapping[str, float]], rules: Mapping[str, Any], *,
           direction: Mapping[str, int] = DIRECTION, definitions: Mapping[str, Any] | None = None) -> dict[str, Any]:
    """Score and tier every case in place; returns the catalog-level complexity block."""
    frozen = rules.get("thresholds")
    if frozen:
        cuts = {f: list(frozen["factors"][f]) for f in direction}
        tier_cuts = list(frozen["complexity_score"])
        source = "frozen_from_config"
    else:
        cuts = {f: cut_points([factors[c["case_id"]][f] for c in cases]) for f in direction}
        tier_cuts = None
        source = "derived_from_this_catalog_quantiles"
    scores = {}
    for case in cases:
        values = factors[case["case_id"]]
        per = {}
        for f in direction:
            g = group(values[f], cuts[f])
            per[f] = g if direction[f] > 0 else 2 - g
        scores[case["case_id"]] = per
    totals = {cid: sum(per.values()) for cid, per in scores.items()}
    if tier_cuts is None:
        tier_cuts = cut_points(list(totals.values()))
    for case in cases:
        cid = case["case_id"]
        case["complexity"] = {
            "version": rules["version"],
            "factors": dict(factors[cid]),
            "factor_scores": scores[cid],
            "complexity_score": totals[cid],
            "complexity_tier": TIERS[group(totals[cid], tier_cuts)],
            "use": "report_and_stratified_evaluation_only",
        }
    return {
        "version": rules["version"],
        "source": source,
        "definitions": dict(definitions) if definitions is not None else {
            k: rules[k] for k in ("near_human_radius_m", "turn_threshold_deg", "path_simplify_m", "width_sample_step_m")
        },
        "direction": dict(direction),
        "thresholds": {"factors": cuts, "complexity_score": tier_cuts},
        "rule": "group 0/1/2 = value <= q1 / <= q2 / above (q at 1/3 and 2/3); harder factor values score higher",
        "group_counts": {
            f: dict(sorted(Counter(scores[c["case_id"]][f] for c in cases).items())) for f in direction
        },
        "tier_counts": dict(sorted(Counter(c["complexity"]["complexity_tier"] for c in cases).items())),
        "use": "report_and_stratified_evaluation_only: never selects or excludes a case",
    }
