"""D-ENV E2: every production case has a witness (researcher decision 2026-12-06).

A witness is a sequence of valid robot actions (``env_rules.RobotActionLimits``: no reverse,
``|vy|``, ``|v|`` and acceleration limits) that brings the robot from its start to within the
D03 goal tolerance inside the D14 soft budget, keeping at least ``m`` from every wall and from
the swept body (``hw(c)`` plus spawn jitter) of every human walking its nominal trajectory
without yielding.

The search runs on a space-time lattice (0.05 m cells, 0.1 s steps). The robot keeps its
initial heading (omega = 0, a subset of the valid actions), velocities change by at most
``a_max dt`` per step, and positions are continuous; lattice cells only deduplicate states.
The search is sound (a returned witness is re-verified exactly at 10 sub-steps per step) but
not complete: ``UNKNOWN`` means no witness was found, never that none exists. UNKNOWN and
INFEASIBLE cases do not enter production.

Witness types (``classify_witness``): ``gap`` (passes between two humans), ``temporal`` (a
human crosses the robot's swept tube: same place, different times, the robot waiting or slowing
outside the human's swept body), ``spatial`` (every human passes beside the tube).
"""

from __future__ import annotations

import heapq
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np
from shapely import contains_xy
from shapely.geometry import LineString, Point, Polygon

from .env_rules import TRACK_DT_S, RobotActionLimits

CELL_M = 0.05
# Wall clearance is looked up on a finer raster (conservative by WALL_CELL_M / sqrt(2)).
WALL_CELL_M = 0.01
# Inflation of every clearance inside the search, so the exact re-check (which samples each
# step 10 times) never fails on a lattice witness.
SEARCH_PAD_M = 0.01
DEFAULT_MAX_EXPANSIONS = 250_000
# B3 (researcher 2026-12-07): at most 60 s of CPU per witness search; beyond it the search
# stops with ``witness_timeout`` and the case is excluded. The expansion cap above is the
# deterministic budget; the CPU cap is a safety net (catalog maxima are recorded).
WITNESS_CPU_LIMIT_S = 60.0
# CPU seconds of every completed search in this process (reported, never stored in a catalog:
# the catalog must not depend on the machine).
SEARCH_CPU_S: list[float] = []
# Standing-still macro durations, in 0.1 s steps.
WAIT_STEPS = (5, 10, 20, 40, 80)
TIME_BUCKET_STEPS = 10
STATIONARY_LIMIT_S = 5.0


@dataclass(frozen=True, slots=True)
class HumanBody:
    entity_id: str
    track: np.ndarray  # [T + 1, 2] world positions at t = k dt
    radius_m: float  # hw(c) + spawn jitter


@dataclass(frozen=True, slots=True)
class SearchProblem:
    polygon: Polygon
    start_xy: tuple[float, float]
    heading_rad: float
    goal_xy: tuple[float, float]
    goal_tolerance_m: float
    budget_s: float
    margin_m: float
    limits: RobotActionLimits
    humans: tuple[HumanBody, ...]


def _velocity_set(limits: RobotActionLimits) -> tuple[list[tuple[float, float]], float]:
    """Robot-frame velocity lattice whose step equals ``a_max dt`` (one change per step)."""
    step = limits.max_accel_mps2 * TRACK_DT_S
    nx = math.floor((limits.max_vx_mps - limits.min_vx_mps) / step + 1e-9)
    ny = math.floor(limits.max_vy_mps / step + 1e-9)
    out = [
        (limits.min_vx_mps + i * step, j * step)
        for i in range(nx + 1)
        for j in range(-ny, ny + 1)
        if math.hypot(limits.min_vx_mps + i * step, j * step) <= limits.max_speed_mps + 1e-9
    ]
    return out, step


class _Raster:
    def __init__(self, polygon: Polygon, clearance: float, goal: tuple[float, float], tol: float):
        minx, miny, maxx, maxy = polygon.bounds
        self.x0, self.y0 = minx, miny
        self.nx = math.ceil((maxx - minx) / CELL_M) + 1
        self.ny = math.ceil((maxy - miny) / CELL_M) + 1
        xs = self.x0 + CELL_M * np.arange(self.nx)
        ys = self.y0 + CELL_M * np.arange(self.ny)
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        # A point maps to the nearest cell centre (at most cell / sqrt(2) away).
        eroded = polygon.buffer(-(clearance + CELL_M / math.sqrt(2)))
        self.free = contains_xy(eroded, gx, gy) if not eroded.is_empty else np.zeros(gx.shape, bool)
        self.goal_dist = self._geodesic(goal, tol, gx, gy)
        fine = polygon.buffer(-(clearance + WALL_CELL_M / math.sqrt(2)))
        self.fnx = math.ceil((maxx - minx) / WALL_CELL_M) + 1
        self.fny = math.ceil((maxy - miny) / WALL_CELL_M) + 1
        fx, fy = np.meshgrid(
            self.x0 + WALL_CELL_M * np.arange(self.fnx),
            self.y0 + WALL_CELL_M * np.arange(self.fny),
            indexing="ij",
        )
        self.wall_free = contains_xy(fine, fx, fy) if not fine.is_empty else np.zeros(fx.shape, bool)

    def wall_ok(self, x: float, y: float) -> bool:
        i = round((x - self.x0) / WALL_CELL_M)
        j = round((y - self.y0) / WALL_CELL_M)
        return 0 <= i < self.fnx and 0 <= j < self.fny and bool(self.wall_free[i, j])

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return round((x - self.x0) / CELL_M), round((y - self.y0) / CELL_M)

    def ok(self, i: int, j: int) -> bool:
        return 0 <= i < self.nx and 0 <= j < self.ny and bool(self.free[i, j])

    def _geodesic(self, goal, tol, gx, gy) -> np.ndarray:
        dist = np.full(self.free.shape, np.inf)
        heap = []
        near = (np.hypot(gx - goal[0], gy - goal[1]) <= tol) & self.free
        for i, j in zip(*np.nonzero(near), strict=True):
            dist[i, j] = 0.0
            heap.append((0.0, int(i), int(j)))
        heapq.heapify(heap)
        moves = [(di, dj, CELL_M * math.hypot(di, dj)) for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]
        while heap:
            d, i, j = heapq.heappop(heap)
            if d > dist[i, j]:
                continue
            for di, dj, w in moves:
                a, b = i + di, j + dj
                if 0 <= a < self.nx and 0 <= b < self.ny and self.free[a, b] and d + w < dist[a, b]:
                    dist[a, b] = d + w
                    heapq.heappush(heap, (d + w, a, b))
        return dist


_RASTERS: dict[tuple, _Raster] = {}


def _raster(polygon: Polygon, clearance: float, goal, tol: float) -> _Raster:
    key = (polygon.wkb, clearance, tuple(goal), tol)
    if key not in _RASTERS:
        if len(_RASTERS) > 64:
            _RASTERS.clear()
        _RASTERS[key] = _Raster(polygon, clearance, tuple(goal), tol)
    return _RASTERS[key]


def _nearest_goal_dist(raster: _Raster, i: int, j: int) -> float:
    best = math.inf
    for a in (i - 1, i, i + 1):
        for b in (j - 1, j, j + 1):
            if raster.ok(a, b):
                best = min(best, raster.goal_dist[a, b] + CELL_M * math.hypot(a - i, b - j))
    return best


_CACHE: dict[str, dict[str, Any]] = {}


def _digest(problem: SearchProblem, max_expansions: int) -> str:
    import hashlib

    h = hashlib.sha256()
    h.update(problem.polygon.wkb)
    h.update(repr((problem.start_xy, problem.heading_rad, problem.goal_xy, problem.goal_tolerance_m,
                   problem.budget_s, problem.margin_m, problem.limits, max_expansions)).encode())
    for body in problem.humans:
        h.update(body.entity_id.encode())
        h.update(repr(body.radius_m).encode())
        h.update(np.ascontiguousarray(body.track, dtype=np.float64).tobytes())
    return h.hexdigest()


def find_witness(
    problem: SearchProblem, *, max_expansions: int = DEFAULT_MAX_EXPANSIONS
) -> dict[str, Any]:
    """Search for a witness; return ``{"status": "WITNESS" | "UNKNOWN", ...}``.

    Deterministic, so results are memoised in-process by a digest of the whole problem."""
    from copy import deepcopy

    key = _digest(problem, max_expansions)
    if key not in _CACHE:
        _CACHE[key] = _find_witness(problem, max_expansions)
    return deepcopy(_CACHE[key])


def _find_witness(problem: SearchProblem, max_expansions: int) -> dict[str, Any]:
    limits = problem.limits
    dt = TRACK_DT_S
    wall_clearance = limits.radius_m + problem.margin_m + SEARCH_PAD_M
    raster = _raster(problem.polygon, wall_clearance, problem.goal_xy, problem.goal_tolerance_m)
    velocities, dv = _velocity_set(limits)
    index = {v: k for k, v in enumerate(velocities)}
    c, s = math.cos(problem.heading_rad), math.sin(problem.heading_rad)
    world = [(vx * c - vy * s, vx * s + vy * c) for vx, vy in velocities]
    successors = []
    for k, (vx, vy) in enumerate(velocities):
        nxt = [k]
        for dx, dy in ((dv, 0.0), (-dv, 0.0), (0.0, dv), (0.0, -dv)):
            key = (round(vx + dx, 9), round(vy + dy, 9))
            match = next((m for v, m in index.items() if abs(v[0] - key[0]) < 1e-9 and abs(v[1] - key[1]) < 1e-9), None)
            if match is not None:
                nxt.append(match)
        successors.append(nxt)
    steps = math.floor(problem.budget_s / dt + 1e-9)
    humans = problem.humans
    radii2 = [(limits.radius_m + h.radius_m + problem.margin_m + SEARCH_PAD_M) ** 2 for h in humans]
    tracks = [h.track for h in humans]
    last = [len(t) - 1 for t in tracks]

    def human_ok(x: float, y: float, t: float) -> bool:
        k0 = math.floor(t + 1e-9)
        frac = t - k0
        for track, r2, n in zip(tracks, radii2, last, strict=True):
            a = track[min(k0, n)]
            b = track[min(k0 + 1, n)]
            hx = a[0] + (b[0] - a[0]) * frac
            hy = a[1] + (b[1] - a[1]) * frac
            if (x - hx) ** 2 + (y - hy) ** 2 < r2:
                return False
        return True

    sx, sy = problem.start_xy
    zero = index[(limits.min_vx_mps, 0.0)]
    i0, j0 = raster.cell(sx, sy)
    if not raster.wall_ok(sx, sy) or not human_ok(sx, sy, 0.0):
        return {"status": "UNKNOWN", "reason": "start_not_clear", "expansions": 0}
    vmax_step = limits.max_speed_mps * dt
    nodes = [(sx, sy, zero, 0, -1, 0)]
    heap = [(raster.goal_dist[i0, j0] / vmax_step, 0, 0)]
    seen = {(i0, j0, "wait", 0)}
    gx, gy = problem.goal_xy
    tol2 = problem.goal_tolerance_m**2
    expansions = 0
    found = None
    import time

    cpu0 = time.process_time()
    while heap and expansions < max_expansions:
        if expansions % 2048 == 0 and time.process_time() - cpu0 > WITNESS_CPU_LIMIT_S:
            return {"status": "UNKNOWN", "reason": "witness_timeout", "expansions": expansions}
        _, _, node_id = heapq.heappop(heap)
        x, y, vel, t, _, _ = nodes[node_id]
        expansions += 1
        if (x - gx) ** 2 + (y - gy) ** 2 <= tol2:
            found = node_id
            break
        if t >= steps:
            continue
        ox, oy = world[vel]
        if vel == zero:
            # Waiting is a macro (stand still for WAIT_STEPS), so time advances in jumps
            # instead of flooding every cell at every step.
            i, j = raster.cell(x, y)
            safe = 0  # half-steps the robot can stand here
            while safe < 2 * min(WAIT_STEPS[-1], steps - t) and human_ok(x, y, t + (safe + 1) * 0.5):
                safe += 1
            for wait in WAIT_STEPS:
                if t + wait > steps or 2 * wait > safe:
                    break
                key = (i, j, "wait", t + wait)
                if key in seen:
                    continue
                seen.add(key)
                nodes.append((x, y, zero, t + wait, node_id, wait))
                h = raster.goal_dist[i, j] if raster.ok(i, j) else _nearest_goal_dist(raster, i, j)
                heapq.heappush(heap, (t + wait + 2.0 * h / vmax_step, len(nodes), len(nodes) - 1))
        for nv in successors[vel]:
            if vel == zero and nv == zero:
                continue
            wx, wy = world[nv]
            nx_, ny_ = x + 0.5 * (ox + wx) * dt, y + 0.5 * (oy + wy) * dt
            i, j = raster.cell(nx_, ny_)
            # Moving states deduplicate per 1 s time bucket (standing states keep exact time):
            # later "waves" after a wait still pass, dead ends do not flood every step.
            key = (i, j, nv, (t + 1) // TIME_BUCKET_STEPS)
            if key in seen or not raster.wall_ok(nx_, ny_):
                continue
            mx, my = x + (0.375 * ox + 0.125 * wx) * dt, y + (0.375 * oy + 0.125 * wy) * dt
            if not (human_ok(mx, my, t + 0.5) and human_ok(nx_, ny_, t + 1.0)):
                continue
            seen.add(key)
            nodes.append((nx_, ny_, nv, t + 1, node_id, 0))
            h = raster.goal_dist[i, j] if raster.ok(i, j) else _nearest_goal_dist(raster, i, j)
            if not math.isfinite(h):
                continue
            # Weighted A* on time: f = t + 2 h (sound; only the optimality is given up).
            heapq.heappush(heap, (t + 1 + 2.0 * h / vmax_step, len(nodes), len(nodes) - 1))
    if found is None:
        return {
            "status": "UNKNOWN",
            "reason": "search_budget_exhausted" if heap else "search_space_exhausted",
            "expansions": expansions,
        }
    SEARCH_CPU_S.append(time.process_time() - cpu0)
    chain = []
    node_id = found
    while node_id >= 0:
        chain.append(nodes[node_id])
        node_id = nodes[node_id][4]
    chain.reverse()
    actions = []
    for n in chain[1:]:
        actions.extend([list(velocities[n[2]]) + [0.0]] * max(1, n[5]))
    verified = verify_witness(problem, actions)
    return {
        "status": "WITNESS" if verified["valid"] else "UNKNOWN",
        "reason": None if verified["valid"] else "exact_check_failed",
        "expansions": expansions,
        "witness": {
            "type": classify_witness(problem, verified["positions"], actions),
            "frame": "robot_base at the initial heading (omega = 0)",
            "dt_s": dt,
            "heading_rad": problem.heading_rad,
            "actions_vx_vy_omega": [[round(a, 9) for a in action] for action in actions],
            "duration_s": round(len(actions) * dt, 9),
            "min_clearance_m": verified["min_clearance_m"],
            "limiting": verified["limiting"],
        },
    }


def _rollout(problem: SearchProblem, actions: Sequence[Sequence[float]], substeps: int):
    c, s = math.cos(problem.heading_rad), math.sin(problem.heading_rad)
    x, y = problem.start_xy
    vx0 = vy0 = 0.0
    out = [(0.0, x, y)]
    dt = TRACK_DT_S
    for k, (vx, vy, _) in enumerate(actions):
        for q in range(1, substeps + 1):
            f = q / substeps
            # Velocity ramps linearly within the step (acceleration <= a_max).
            ax = vx0 * f + 0.5 * (vx - vx0) * f * f
            ay = vy0 * f + 0.5 * (vy - vy0) * f * f
            px = x + (ax * c - ay * s) * dt
            py = y + (ax * s + ay * c) * dt
            out.append((k + f, px, py))
        x, y = out[-1][1], out[-1][2]
        vx0, vy0 = vx, vy
    return out


def verify_witness(problem: SearchProblem, actions: Sequence[Sequence[float]]) -> dict[str, Any]:
    """Exact re-check: limits, budget, goal, and clearance at 10 sub-steps per step."""
    limits = problem.limits
    prev = (0.0, 0.0)
    errors = []
    for vx, vy, omega in actions:
        if vx < limits.min_vx_mps - 1e-9 or vx > limits.max_vx_mps + 1e-9:
            errors.append("vx")
        if abs(vy) > limits.max_vy_mps + 1e-9 or math.hypot(vx, vy) > limits.max_speed_mps + 1e-9:
            errors.append("vy/speed")
        if omega != 0.0:
            errors.append("omega")
        if math.hypot(vx - prev[0], vy - prev[1]) > limits.max_accel_mps2 * TRACK_DT_S + 1e-9:
            errors.append("acceleration")
        prev = (vx, vy)
    samples = _rollout(problem, actions, 10)
    boundary = problem.polygon.boundary
    best, limiting = math.inf, None
    for t, x, y in samples:
        point = Point(x, y)
        wall = boundary.distance(point) - limits.radius_m
        if not problem.polygon.contains(point):
            wall = -wall
        if wall < best:
            best, limiting = wall, "wall"
        k0 = math.floor(t + 1e-9)
        for h in problem.humans:
            n = len(h.track) - 1
            a, b = h.track[min(k0, n)], h.track[min(k0 + 1, n)]
            f = t - k0
            gap = math.hypot(x - (a[0] + (b[0] - a[0]) * f), y - (a[1] + (b[1] - a[1]) * f))
            gap -= limits.radius_m + h.radius_m
            if gap < best:
                best, limiting = gap, h.entity_id
    end = samples[-1]
    reached = math.hypot(end[1] - problem.goal_xy[0], end[2] - problem.goal_xy[1]) <= problem.goal_tolerance_m + 1e-9
    in_budget = len(actions) * TRACK_DT_S <= problem.budget_s + 1e-9
    valid = not errors and reached and in_budget and best >= problem.margin_m - 1e-9
    return {
        "valid": valid,
        "errors": sorted(set(errors)),
        "reached_goal": reached,
        "within_budget": in_budget,
        "min_clearance_m": round(best, 6),
        "limiting": limiting,
        "positions": [(x, y) for _, x, y in samples[::10]],
    }


def classify_witness(problem, positions, actions) -> str:
    """``gap``: at one time two humans flank the robot (within reach along its heading, on
    opposite sides). ``temporal``: some human enters the robot's swept tube (path buffered by
    ``r + hw + m``), so robot and human use the same place at different times. ``spatial``:
    every human stays outside the tube (passes beside)."""
    del actions
    c, s = math.cos(problem.heading_rad), math.sin(problem.heading_rad)
    reach = problem.limits.radius_m + problem.margin_m
    for k, (x, y) in enumerate(positions):
        sides = set()
        for h in problem.humans:
            hx, hy = h.track[min(k, len(h.track) - 1)]
            along = (hx - x) * c + (hy - y) * s
            lateral = -(hx - x) * s + (hy - y) * c
            if abs(along) <= h.radius_m + reach:
                sides.add(lateral > 0)
        if len(sides) == 2:
            return "gap"
    path = LineString(positions) if len(positions) > 1 else Point(positions[0])
    for h in problem.humans:
        tube = path.buffer(h.radius_m + reach)
        if contains_xy(tube, h.track[: len(positions), 0], h.track[: len(positions), 1]).any():
            return "temporal"
    return "spatial"


# ------------------------------------------------------------------- tracks and E2.4 checks


def straight_until_contact(
    polygon: Polygon, start: Sequence[float], goal: Sequence[float], speed: float, hw: float, horizon_s: float
) -> np.ndarray:
    """NC track: straight to the goal, ignoring robot and waypoints; a body that touches a
    wall stops there for good (the motion guard rejects every further step into the wall)."""
    from .env_rules import RouteLeg, nominal_track

    line = LineString([tuple(start[:2]), tuple(goal[:2])])
    length = line.length
    inner = polygon.buffer(-hw)
    stop = tuple(goal[:2])
    if not inner.covers(line):
        n = max(2, math.ceil(length / 0.01))
        for q in range(1, n + 1):
            p = line.interpolate(length * q / n)
            if not inner.covers(p):
                back = line.interpolate(length * (q - 1) / n)
                stop = (back.x, back.y)
                break
    return nominal_track(start[:2], [RouteLeg(stop)], speed, horizon_s)


def interaction_zone(robot_path: Sequence[Sequence[float]], width_m: float) -> Polygon:
    return LineString([tuple(p) for p in robot_path]).buffer(width_m)


def stationary_spells(track: np.ndarray, min_s: float = STATIONARY_LIMIT_S) -> list[tuple[int, int]]:
    """Index ranges ``[a, b]`` where the body does not move for at least ``min_s``."""
    out, a = [], 0
    moving = np.hypot(*np.diff(track, axis=0).T) > 1e-9
    for k in range(len(moving) + 1):
        if k == len(moving) or moving[k]:
            if (k - a) * TRACK_DT_S >= min_s - 1e-9:
                out.append((a, k))
            a = k + 1
    return out


def clearance_checks(
    problem: SearchProblem, robot_path: Sequence[Sequence[float]], free_time_s: float
) -> dict[str, Any]:
    """E2.4: every human leaves the interaction zone before ``budget - free_time``; a human
    still for more than 5 s keeps the robot's free space connected start -> goal (checked
    with that human as a static obstacle)."""
    limits = problem.limits
    report: dict[str, Any] = {"humans": {}, "ok": True}
    for h in problem.humans:
        zone = interaction_zone(robot_path, limits.radius_m + h.radius_m + problem.margin_m)
        inside = contains_xy(zone, h.track[:, 0], h.track[:, 1])
        leave = None
        if not inside[-1]:
            idx = np.nonzero(inside)[0]
            leave = 0.0 if len(idx) == 0 else float((idx[-1] + 1) * TRACK_DT_S)
        entry = {"leaves_zone_s": leave, "stationary_spells": []}
        deadline = problem.budget_s - free_time_s
        if leave is not None and leave > deadline + 1e-9:
            entry["error"] = f"leaves the interaction zone at {leave:.1f} s > {deadline:.1f} s"
            report["ok"] = False
        for a, b in stationary_spells(h.track):
            x, y = h.track[a]
            if not contains_xy(zone, x, y):
                continue
            static = SearchProblem(
                polygon=problem.polygon.difference(Point(x, y).buffer(h.radius_m + 1e-6, 32)),
                start_xy=problem.start_xy,
                heading_rad=problem.heading_rad,
                goal_xy=problem.goal_xy,
                goal_tolerance_m=problem.goal_tolerance_m,
                budget_s=10 * problem.budget_s,
                margin_m=problem.margin_m,
                limits=limits,
                humans=(),
            )
            connected = find_witness(static)["status"] == "WITNESS"
            entry["stationary_spells"].append(
                {"from_s": a * TRACK_DT_S, "to_s": b * TRACK_DT_S, "xy": [float(x), float(y)],
                 "static_connected": connected}
            )
            if not connected:
                entry["error"] = "stationary human blocks the only passage"
                report["ok"] = False
        report["humans"][h.entity_id] = entry
    return report


def free_travel_time(problem: SearchProblem) -> float | None:
    empty = SearchProblem(**{**{f: getattr(problem, f) for f in problem.__dataclass_fields__}, "humans": ()})
    result = find_witness(empty)
    return result["witness"]["duration_s"] if result["status"] == "WITNESS" else None


def solve_case(problem: SearchProblem, robot_path: Sequence[Sequence[float]]) -> dict[str, Any]:
    """Witness plus the E2.4 checks for one human-trajectory hypothesis."""
    free = free_travel_time(problem)
    if free is None:
        return {"status": "UNKNOWN", "reason": "no_static_path"}
    checks = clearance_checks(problem, robot_path, free)
    if not checks["ok"]:
        # A stuck or late human rules the case out whatever the robot does.
        return {"status": "UNKNOWN", "reason": "permanent_block_or_late_clearance",
                "free_travel_s": free, "e2_4": checks}
    result = find_witness(problem)
    result["free_travel_s"] = free
    result["e2_4"] = checks
    return result


def human_bodies(
    tracks: Mapping[str, np.ndarray], hws: Mapping[str, float], jitter: Mapping[str, float]
) -> tuple[HumanBody, ...]:
    return tuple(
        HumanBody(h, tracks[h], float(hws[h]) + float(jitter.get(h, 0.0))) for h in sorted(tracks)
    )


def case_problem(
    case: Mapping[str, Any], polygon: Polygon, env, *, mode: str = "nominal"
) -> tuple[SearchProblem, list]:
    """The witness problem of a compiled case.

    ``nominal``: every human walks its authored route (waypoints included) at its configured
    speed and never yields (ID backends). ``noncooperative``: the scripted_noncoop motion,
    along its reference path (``nc_paths``): straight to the goal when that segment keeps the
    D13-A lane distance, else the bent wall-avoiding path."""
    from .env_rules import RouteLeg, nominal_track

    robot = case["actors"]["robot"]
    hws = case["env_rules"]["hw_by_human_m"]
    horizon = float(case["timeout_s"]) + TRACK_DT_S
    tracks = {}
    for human, actor in case["actors"].items():
        if human == "robot":
            continue
        speed = float(actor["preferred_speed_mps"])
        route = case["actor_route_checks"][human]["interaction_route_xy_m"]
        legs = actor.get("route_legs")
        if mode == "noncooperative":
            # scripted_noncoop: one backend speed for every human along its reference path
            # (straight to the goal when that segment is free, backend v1 motion).
            nc_speed = float(
                case.get("backend_configs", {}).get("scripted_noncoop", {}).get("speed_mps", speed)
            )
            ref = case.get("noncooperative_reference_paths", {}).get(human)
            if ref is None or ref["straight"] or ref["path_xy_m"] is None:
                tracks[human] = straight_until_contact(
                    polygon, route[0], route[-1], nc_speed, float(hws[human]), horizon
                )
            else:
                path = ref["path_xy_m"]
                tracks[human] = nominal_track(path[0], [RouteLeg(tuple(p)) for p in path[1:]], nc_speed, horizon)
        else:
            schedule = (
                [RouteLeg(tuple(leg["target_xy_m"]), float(leg["depart_s"])) for leg in legs]
                if legs
                else [RouteLeg(tuple(p)) for p in route[1:]]
            )
            tracks[human] = nominal_track(route[0], schedule, speed, horizon)
    problem = SearchProblem(
        polygon=polygon,
        start_xy=tuple(robot["pose_world_m_rad"][:2]),
        heading_rad=float(robot["pose_world_m_rad"][2]),
        goal_xy=tuple(robot["goal_world_m"]),
        goal_tolerance_m=env.goal_tolerance_m,
        budget_s=float(case["timeout_s"]),
        margin_m=env.planning_margin_m,
        limits=env.limits,
        humans=human_bodies(tracks, hws, case.get("spawn_jitter_m", {})),
    )
    return problem, case["actor_route_checks"]["robot"]["static_shortest_path_xy_m"]


def noncooperative_wall_blocked(case: Mapping[str, Any], polygon: Polygon) -> list[str]:
    """Humans whose scripted_noncoop motion would hit a wall or pillar.

    Backend v2 (A2, 2026-12-07) follows the wall-avoiding reference path, so a human is blocked
    only when it has no reference path in the lane space, or its path (stored or recomputed)
    comes closer to a wall than ``r + margin``. Such a case does not admit NC."""
    from .nc_paths import wall_clearance_m

    required = float(case["human_lane_rule"]["required_min_wall_distance_m"])
    paths = case.get("noncooperative_reference_paths", {})
    blocked = []
    for human in sorted(case["actors"]):
        if human == "robot":
            continue
        ref = paths.get(human)
        if ref is None or ref.get("path_xy_m") is None or wall_clearance_m(polygon, ref["path_xy_m"]) < required - 1e-9:
            blocked.append(human)
    return blocked
