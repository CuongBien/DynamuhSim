"""D-ENV E4: card OS, open rooms with groups of humans (researcher decision 2026-12-06).

Rooms (width x length) from the P1 profile, 0-2 static pillars, robot start and goal near the
two short sides. Four patterns, every parameter drawn deterministically from a hash of
(pattern, room, trial index) and recorded in the catalog:

* ``OS_DISPERSE``: a group of 3-5 stands around C ahead of the robot, waits, then fans out to
  goals on the room boundary (evenly spread angles +- noise).
* ``OS_CONVERGE``: 3-5 humans walk from different boundary points to a rendezvous M near the
  robot line, arrive within the spread, stay together, then leave by one exit or fan out.
* ``OS_PARALLEL``: 2-3 parallel lanes of humans crossing the robot line (60-90 deg) or along
  it, same or opposite directions, consecutive humans in a lane 0.8-3.0 m apart.
* ``OS_SPLIT``: a group of 2-4 walks head-on towards the robot and splits symmetrically to both
  sides 2-3 m before the nominal meeting point.

Group spacing: across >= hw(a) + hw(b) + extra, along >= the configured distance. Group speed
from the configured range, members +- jitter, never above the human runtime cap. Every
spawn, waypoint and goal keeps the D13 lane distance from walls and pillars. Candidates that
break a rule are rejected here; the solvability witness (E2) decides the rest.
"""

from __future__ import annotations

import hashlib
import itertools
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

from shapely.geometry import LineString, Point, box

PATTERNS = ("OS_DISPERSE", "OS_CONVERGE", "OS_PARALLEL", "OS_SPLIT")


class Rejected(ValueError):
    """A sampled candidate breaks a hard OS rule; the next trial index is drawn."""


class _Draw:
    """Deterministic uniforms from SHA-256 of a key and a field name."""

    def __init__(self, key: str):
        self.key = key
        self.record: dict[str, Any] = {}

    def u(self, name: str) -> float:
        digest = hashlib.sha256(f"{self.key}|{name}".encode()).digest()
        return int.from_bytes(digest[:8], "big") / 2**64

    def uniform(self, name: str, lo: float, hi: float) -> float:
        value = lo + (hi - lo) * self.u(name)
        self.record[name] = value
        return value

    def integer(self, name: str, lo: int, hi: int) -> int:
        value = lo + min(int(self.u(name) * (hi - lo + 1)), hi - lo)
        self.record[name] = value
        return value

    def choice(self, name: str, options: Sequence[Any]) -> Any:
        value = options[min(int(self.u(name) * len(options)), len(options) - 1)]
        self.record[name] = value
        return value


@dataclass
class Candidate:
    case_id: str
    pattern: str
    room_m: tuple[float, float]  # width, length
    trial: int
    pillars_xy_m: list[tuple[float, float]]
    robot_start: tuple[float, float, float]
    robot_goal: tuple[float, float]
    humans: list[dict[str, Any]] = field(default_factory=list)
    params: dict[str, Any] = field(default_factory=dict)
    pillar_radius_m: float | None = None
    boxes_xywh_m: tuple[tuple[float, float, float, float], ...] = ()
    static_human_proxy_yaws_rad: tuple[float, ...] = ()


def _unit(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dy)
    return dx / n, dy / n


def generate(
    pattern: str,
    room_m: Sequence[float],
    trial: int,
    rules: Mapping[str, Any],
    hw_by_index: Sequence[float],
    *,
    lane_from_wall_m: float,
    robot_radius_m: float,
    margin_m: float,
    max_human_speed_mps: float,
    spawn_jitter_m: float = 0.0,
    seed_namespace: str | None = None,
) -> Candidate:
    """One OS candidate; raises ``Rejected`` when a hard rule fails."""
    if pattern not in PATTERNS:
        raise ValueError(f"unknown OS pattern {pattern}")
    width, length = float(room_m[0]), float(room_m[1])
    room_id = f"{width:g}x{length:g}"
    diversity = rules.get("layout_diversity")
    key = f"{pattern}|{room_id}|{trial}"
    namespace = seed_namespace or ("p1/v2" if diversity else None)
    draw = _Draw(f"{namespace}|{key}" if namespace else key)
    if diversity:
        width += draw.uniform("room_width_delta_m", -diversity["room_jitter_m"], diversity["room_jitter_m"])
        length += draw.uniform("room_length_delta_m", -diversity["room_jitter_m"], diversity["room_jitter_m"])
    hx, hy = length / 2, width / 2
    clear = float(rules["robot_wall_clearance_m"])
    sx = -hx + clear + draw.uniform("robot_start_x_extra", 0.0, 0.5)
    gx = hx - clear - draw.uniform("robot_goal_x_extra", 0.0, 0.5)
    lateral = min(hy - clear, diversity["robot_lateral_jitter_m"]) if diversity else hy - clear
    sy = draw.uniform("robot_start_y", -lateral, lateral)
    gy = draw.uniform("robot_goal_y", -lateral, lateral)
    if math.hypot(gx - sx, gy - sy) < float(rules["robot_min_straight_m"]):
        raise Rejected("robot start-goal distance below the minimum")
    yaw = math.atan2(gy - sy, gx - sx)
    start, goal = (sx, sy), (gx, gy)
    pillars = _pillars(draw, rules, width, length, start, goal, robot_radius_m, margin_m)
    radius = float(rules["pillar_diameter_m"]) / 2
    free = box(-hx, -hy, hx, hy)
    for pillar in pillars:
        free = free.difference(Point(pillar).buffer(radius, 64))
    lane_space = free.buffer(-lane_from_wall_m)
    candidate = Candidate(
        case_id=f"os_{pattern[3:].lower()}_{room_id.replace('.', 'p')}_{'v2_' if diversity else ''}t{trial:03d}",
        pattern=pattern,
        room_m=(width, length),
        trial=trial,
        pillars_xy_m=pillars,
        robot_start=(sx, sy, yaw),
        robot_goal=goal,
    )
    # Boundary points also absorb the spawn jitter along their first leg.
    ctx = _Context(
        draw, rules, start, goal, lane_space, hw_by_index, max_human_speed_mps, hx, hy,
        lane_from_wall_m + spawn_jitter_m + 0.01,
    )
    {
        "OS_DISPERSE": _disperse,
        "OS_CONVERGE": _converge,
        "OS_PARALLEL": _parallel,
        "OS_SPLIT": _split,
    }[pattern](ctx)
    for index, human in enumerate(ctx.humans):
        human["id"] = f"human_{index + 1:02d}"
        for point in (human["start"], *(leg["target_xy_m"] for leg in human["legs"])):
            if not lane_space.contains(Point(point)):
                raise Rejected(f"{human['id']} point {point} breaks the lane distance")
        first = human["legs"][0]["target_xy_m"]
        human["yaw"] = math.atan2(first[1] - human["start"][1], first[0] - human["start"][0])
    _check_spawn_separation(ctx.humans, hw_by_index)
    candidate.humans = ctx.humans
    candidate.params = {"room_id": room_id, **draw.record}
    if diversity:
        candidate.params["room_nominal_m"] = list(room_m)
    return candidate


@dataclass
class _Context:
    draw: _Draw
    rules: Mapping[str, Any]
    start: tuple[float, float]
    goal: tuple[float, float]
    lane_space: Any
    hw: Sequence[float]
    vmax: float
    hx: float
    hy: float
    lane: float
    humans: list[dict[str, Any]] = field(default_factory=list)

    @property
    def u(self):
        return _unit(self.start, self.goal)

    @property
    def n(self):
        ux, uy = self.u
        return -uy, ux

    def speeds(self, count: int) -> list[float]:
        lo, hi = self.rules["group_speed_mps"]
        group = self.draw.uniform("group_speed", lo, hi)
        jitter = float(self.rules["member_speed_jitter_mps"])
        return [
            min(self.vmax, max(0.1, group + self.draw.uniform(f"speed_jitter_{k}", -jitter, jitter)))
            for k in range(count)
        ]

    def formation(self, count: int, base: int = 0) -> list[tuple[float, float]]:
        """(along, across) offsets of a compact group in the robot frame: rows of at most 3,
        neighbours across >= hw(a) + hw(b) + extra, rows along >= the configured distance."""
        extra = float(self.rules["group_lateral_extra_m"])
        along = float(self.rules["group_longitudinal_m"])
        out = []
        rows = [list(range(k, min(k + 3, count))) for k in range(0, count, 3)]
        for r, row in enumerate(rows):
            widths = [self.hw[base + k] for k in row]
            xs = [0.0]
            for a, b in itertools.pairwise(widths):
                xs.append(xs[-1] + a + b + extra)
            shift = xs[-1] / 2
            out.extend((-r * along, x - shift) for x in xs)
        return out

    def point(self, origin, along, across):
        (ux, uy), (nx, ny) = self.u, self.n
        return (origin[0] + along * ux + across * nx, origin[1] + along * uy + across * ny)

    def clamp(self, p) -> tuple[float, float]:
        """Project a goal or boundary point into the lane-inset room rectangle."""
        lx, ly = self.hx - self.lane, self.hy - self.lane
        return (min(max(p[0], -lx), lx), min(max(p[1], -ly), ly))

    def boundary_hit(self, origin, angle) -> tuple[float, float]:
        """Point on the lane-inset room boundary along a ray from ``origin``."""
        inset_x, inset_y = self.hx - self.lane, self.hy - self.lane
        dx, dy = math.cos(angle), math.sin(angle)
        ts = []
        for c, d, limit in ((origin[0], dx, inset_x), (origin[1], dy, inset_y)):
            if abs(d) > 1e-12:
                ts.extend(t for t in ((limit - c) / d, (-limit - c) / d) if t > 0)
        t = min(ts)
        return (origin[0] + t * dx, origin[1] + t * dy)


def _pillars(draw, rules, width, length, start, goal, robot_radius, margin):
    lo, hi = rules["pillar_count"]
    count = draw.integer("pillar_count", int(lo), int(hi))
    radius = float(rules["pillar_diameter_m"]) / 2
    keep = radius + robot_radius + margin + float(rules["pillar_endpoint_clearance_m"])
    out: list[tuple[float, float]] = []
    for k in range(count):
        for attempt in range(20):
            x = draw.uniform(f"pillar_{k}_x_{attempt}", -length / 2 + 0.8, length / 2 - 0.8)
            y = draw.uniform(f"pillar_{k}_y_{attempt}", -width / 2 + 0.8, width / 2 - 0.8)
            if math.dist((x, y), start) > keep and math.dist((x, y), goal) > keep and all(
                math.dist((x, y), p) > 2 * radius + 2 * (robot_radius + margin) + 0.1 for p in out
            ):
                out.append((x, y))
                break
        else:
            raise Rejected("no valid pillar position")
    return out


def _check_spawn_separation(humans, hw):
    for i, a in enumerate(humans):
        for j in range(i + 1, len(humans)):
            b = humans[j]
            if math.dist(a["start"], b["start"]) < hw[i] + hw[j] + 0.05:
                raise Rejected(f"{a['id']}/{b['id']} spawns overlap")


def _disperse(ctx: _Context) -> None:
    d, rules = ctx.draw, ctx.rules["disperse"]
    count = d.integer("group_size", *ctx.rules["group_size"]["OS_DISPERSE"])
    ahead = d.uniform("center_ahead_m", *rules["center_ahead_m"])
    offset = d.uniform("center_offset_m", *rules["center_offset_m"]) * d.choice("center_side", (-1, 1))
    centre = ctx.point(ctx.start, ahead, offset)
    wait = d.uniform("wait_s", *rules["wait_s"])
    base = d.uniform("fan_base_angle", 0.0, 2 * math.pi)
    noise = math.radians(float(rules["angle_noise_deg"]))
    speeds = ctx.speeds(count)
    for k, (along, across) in enumerate(ctx.formation(count)):
        spawn = ctx.point(centre, along, across)
        angle = base + 2 * math.pi * k / count + d.uniform(f"fan_noise_{k}", -noise, noise)
        goal = ctx.boundary_hit(spawn, angle)
        ctx.humans.append(
            {"start": spawn, "speed_mps": speeds[k], "group_id": "group_01",
             "legs": [{"target_xy_m": goal, "depart_s": wait}]}
        )


def _converge(ctx: _Context) -> None:
    d, rules = ctx.draw, ctx.rules["converge"]
    count = d.integer("group_size", *ctx.rules["group_size"]["OS_CONVERGE"])
    path = math.dist(ctx.start, ctx.goal)
    along = d.uniform("rendezvous_along_fraction", *rules["rendezvous_along_fraction"]) * path
    offset = d.uniform("rendezvous_offset_m", *rules["rendezvous_offset_m"]) * d.choice("rendezvous_side", (-1, 1))
    meet = ctx.point(ctx.start, along, offset)
    base = d.uniform("source_base_angle", 0.0, 2 * math.pi)
    speeds = ctx.speeds(count)
    slots = [ctx.point(meet, a, c) for a, c in ctx.formation(count)]
    sources = [
        ctx.boundary_hit(slots[k], base + 2 * math.pi * k / count + d.uniform(f"source_noise_{k}", -0.3, 0.3))
        for k in range(count)
    ]
    walk = [math.dist(sources[k], slots[k]) / speeds[k] for k in range(count)]
    first = max(walk)
    arrivals = [first + d.uniform(f"arrival_offset_{k}", 0.0, float(rules["arrival_spread_s"])) for k in range(count)]
    dwell = d.uniform("dwell_s", *rules["dwell_s"])
    leave = max(arrivals) + dwell
    mode = d.choice("leave_mode", ("one_exit", "fan_out"))
    exit_angle = d.uniform("exit_angle", 0.0, 2 * math.pi)
    for k in range(count):
        if mode == "one_exit":
            (ox, oy) = ctx.boundary_hit(meet, exit_angle)
            tx, ty = -math.sin(exit_angle), math.cos(exit_angle)
            spread = (k - (count - 1) / 2) * float(ctx.rules["group_longitudinal_m"])
            goal = ctx.clamp((ox + spread * tx, oy + spread * ty))
        else:
            goal = ctx.boundary_hit(slots[k], exit_angle + 2 * math.pi * k / count)
        ctx.humans.append(
            {"start": sources[k], "speed_mps": speeds[k], "group_id": "group_01",
             "legs": [
                 {"target_xy_m": slots[k], "depart_s": round(arrivals[k] - walk[k], 6)},
                 {"target_xy_m": goal, "depart_s": round(leave, 6)},
             ]}
        )


def _parallel(ctx: _Context) -> None:
    d, rules = ctx.draw, ctx.rules["parallel"]
    lanes = d.integer("lanes", *rules["lanes"])
    spacing = d.uniform("lane_spacing_m", *rules["lane_spacing_m"])
    orientation = d.choice("orientation", ("crossing", "crossing", "along"))
    heading = math.atan2(ctx.u[1], ctx.u[0])
    if orientation == "crossing":
        angle = math.radians(d.uniform("crossing_angle_deg", *rules["crossing_angle_deg"]))
        heading += angle * d.choice("crossing_side", (-1, 1))
    mid = ((ctx.start[0] + ctx.goal[0]) / 2, (ctx.start[1] + ctx.goal[1]) / 2)
    lx, ly = math.cos(heading), math.sin(heading)
    nx, ny = -ly, lx
    # Groups hold 2-5 humans: with 3 lanes the last lane keeps fewer humans.
    per_lane = [int(rules["humans_per_lane"])] * lanes
    while sum(per_lane) > int(rules["max_humans"]):
        fullest = max(per_lane)
        last = max(j for j, n in enumerate(per_lane) if n == fullest)
        per_lane[last] -= 1
    speeds = ctx.speeds(sum(per_lane))
    k = 0
    for lane in range(lanes):
        off = (lane - (lanes - 1) / 2) * spacing
        centre = (mid[0] + off * nx, mid[1] + off * ny)
        sign = d.choice(f"lane_{lane}_direction", (1, -1))
        direction = math.atan2(sign * ly, sign * lx)
        entry = ctx.boundary_hit(centre, direction + math.pi)
        exit_ = ctx.boundary_hit(centre, direction)
        ux, uy = math.cos(direction), math.sin(direction)
        gaps = [0.0]
        for g in range(1, per_lane[lane]):
            gaps.append(gaps[-1] + d.uniform(f"lane_{lane}_gap_{g}", *rules["gap_m"]))
        for along in reversed(gaps):
            start = (entry[0] + along * ux, entry[1] + along * uy)
            back = gaps[-1] - along
            goal = (exit_[0] - back * ux, exit_[1] - back * uy)
            if math.dist(start, goal) < 1.0:
                raise Rejected("lane too short")
            ctx.humans.append(
                {"start": start, "speed_mps": speeds[k], "group_id": f"lane_{lane + 1:02d}",
                 "legs": [{"target_xy_m": goal, "depart_s": 0.0}]}
            )
            k += 1


def _split(ctx: _Context) -> None:
    d, rules = ctx.draw, ctx.rules["split"]
    count = d.integer("group_size", *ctx.rules["group_size"]["OS_SPLIT"])
    speeds = ctx.speeds(count)
    vref = float(rules["robot_reference_speed_mps"])
    distance = d.uniform("split_distance_m", *rules["split_distance_m"])
    lateral = d.uniform("split_lateral_m", *rules["split_lateral_m"])
    # The group walks towards the robot (-u): its rows trail on the goal side, the last row at
    # the robot goal.
    formation = [(-a, c) for a, c in ctx.formation(count)]  # a >= 0: rows behind the front
    rows = max(a for a, _ in formation)
    front = math.dist(ctx.start, ctx.goal) - rows
    v = min(speeds)
    t_split = max(0.0, (front - distance) / (v + vref))
    split_front = front - v * t_split
    # Symmetric split: members ordered across; the left half goes left, the right half right,
    # a middle member follows the hashed side.
    order = sorted(range(count), key=lambda k: formation[k][1])
    rank = {k: r for r, k in enumerate(order)}
    middle_side = d.choice("middle_side", (-1, 1))
    end_front = -0.3  # just behind the robot start, still inside the room (lane rule checked)
    for k in range(count):
        a, c = formation[k]
        if count % 2 and rank[k] == count // 2:
            side = middle_side
        else:
            side = -1 if rank[k] < count / 2 else 1
        across = side * (lateral + abs(c))
        ctx.humans.append(
            {"start": ctx.point(ctx.start, front + a, c), "speed_mps": speeds[k], "group_id": "group_01",
             "legs": [
                 {"target_xy_m": ctx.point(ctx.start, split_front + a, c), "depart_s": 0.0},
                 {"target_xy_m": ctx.clamp(ctx.point(ctx.start, split_front + a - 1.0, across)), "depart_s": 0.0},
                 {"target_xy_m": ctx.clamp(ctx.point(ctx.start, end_front + a, across)), "depart_s": 0.0},
             ]}
        )


def route_points(human: Mapping[str, Any]) -> list[tuple[float, float]]:
    return [tuple(human["start"]), *(tuple(leg["target_xy_m"]) for leg in human["legs"])]


def straight_line(start, goal) -> LineString:
    return LineString([start, goal])
