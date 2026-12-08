"""Hash-authored D-WORLD-2 layouts for existing MuJoCo world types."""

from __future__ import annotations

import json
from dataclasses import dataclass
from math import dist

from .layout_diversity import CorridorVariant
from .open_space import Candidate, Rejected, _Draw
from .world_diversity import (
    CorridorWorld,
    _actor,
    _circle,
    _human,
    check_endpoint_spacing,
    corridor_world,
)
from .world_semantics import _tag, zone_draw

FP_WIDTHS = (1.2, 1.5, 1.7, 1.9, 2.1, 2.4)
FP_SOURCES = (
    "https://arxiv.org/abs/2305.01303",
    "https://arxiv.org/abs/2409.12471",
    "https://arxiv.org/abs/2206.06994",
    "https://arxiv.org/abs/2306.11290",
)


def _overrides(fields):
    return [
        f"{'+' if key.startswith('+') else ''}worlds.{key.lstrip('+')}={json.dumps(value)}"
        for key, value in fields.items()
    ]


def _sample(draw, label, region):
    return zone_draw(draw, label, region, region)


def _tee(draw, width, lane, env):
    length = draw.uniform("main_length_m", 13.0, 18.0)
    depth = draw.uniform("room_depth_m", 4.0, 6.0)
    room_length = draw.uniform("room_length_m", 5.0, 8.0)
    x = draw.uniform("junction_x_m", -1.7, 1.7)
    low, high = x - room_length / 2, x + room_length / 2
    top = width / 2 + depth
    entrance = (-length / 2 + 0.68, -width / 2 + 0.26, low - 0.32, width / 2 - 0.26)
    exit_zone = (x - 0.65, top - 1.17, x + 0.65, top - 0.62)
    start = _sample(draw, "robot_entrance", entrance)
    goal = _sample(draw, "robot_room_goal", exit_zone)
    hw = env.hw_by_human([f"human_{k + 1:02d}" for k in range(4)])
    limit = max(k for k in range(1, 5) if k == 1 or width >= env.w_multi_min(list(hw.values())[:k]))
    n = draw.choice("people_count", (1, 1, 1, limit))
    pairs, roles = [], []
    for i in range(n):
        y = width / 2 + depth * 0.48 + i * 0.90
        west = (low + lane + 0.09, y - 0.12, low + lane + 0.46, y + 0.12)
        east = (high - lane - 0.46, y - 0.12, high - lane - 0.09, y + 0.12)
        a, b = (west, east) if draw.u("crossing_direction") < 0.5 else (east, west)
        roles.append((a, b))
        pairs.append((_sample(draw, f"waiting_{i}", a), _sample(draw, f"exit_{i}", b)))
    fields = {
        "length_m": length, "width_m": width, "passing_bay_center_x_m": x,
        "passing_bay_length_m": room_length, "passing_bay_width_m": width + depth,
    }
    modules = [
        ["corridor", -length / 2, -width / 2, low, width / 2],
        ["tee_junction", low, -width / 2, high, width / 2],
        ["corridor", high, -width / 2, length / 2, width / 2],
        ["room", low, width / 2, high, top],
    ]
    return "passing_bay", fields, modules, (entrance, exit_zone, roles), start, goal, pairs, width


def _elbow(draw, width, lane):
    west = draw.uniform("west_arm_m", 4.8, 8.4)
    north = draw.uniform("north_arm_m", 3.2, 6.0)
    h = width / 2
    safe = h - lane - 0.025
    entrance = (-west - h + 0.5, -0.18, -west - h + 1.15, 0.18)
    exit_zone = (0.14, north + h - 1.05, 0.25, north + h - 0.55)
    start = _sample(draw, "robot_entrance", entrance)
    goal = _sample(draw, "robot_exit", exit_zone)
    crossing = goal[1] - draw.uniform("crossing_before_goal_m", 0.85, 1.10)
    a = (-safe, crossing - 0.13, -safe * 0.80, crossing + 0.13)
    b = (safe * 0.80, crossing - 0.13, safe, crossing + 0.13)
    if draw.u("crossing_direction") < 0.5:
        a, b = b, a
    pairs = [(_sample(draw, "waiting", a), _sample(draw, "crossing_exit", b))]
    fields = {
        "length_m": west, "width_m": width, "+turn_length_m": north,
    }
    modules = [
        ["corridor", -west - h, -h, -h, h],
        ["elbow", -h, -h, h, h],
        ["corridor", -h, h, h, north + h],
    ]
    return "corridor_l", fields, modules, (entrance, exit_zone, [(a, b)]), start, goal, pairs, width


def _door(draw, lane):
    width = FP_WIDTHS[0]
    gap = draw.uniform("door_gap_m", 1.06, 1.18)
    thickness = draw.uniform("door_thickness_m", 0.10, 0.25)
    inset = (width - gap) / 2 - 0.004
    offset = draw.uniform("door_offset_y_m", -inset, inset)
    left = draw.uniform("west_corridor_m", 4.6, 7.2)
    right = draw.uniform("room_length_m", 5.0, 8.0)
    w = draw.uniform("room_width_m", 4.0, 6.0)
    entrance = (-left + 0.55, offset - 0.08, -left + 1.3, offset + 0.08)
    exit_zone = (right - 1.12, -1.0, right - 0.65, 1.0)
    start = _sample(draw, "robot_entrance", entrance)
    goal = _sample(draw, "robot_room_goal", exit_zone)
    a = (1.6, -w / 2 + lane + 0.10, 2.8, -w / 2 + lane + 0.48)
    b = (1.6, w / 2 - lane - 0.48, 2.8, w / 2 - lane - 0.10)
    if draw.u("crossing_direction") < 0.5:
        a, b = b, a
    pairs = [(_sample(draw, "waiting", a), _sample(draw, "crossing_exit", b))]
    fields = {
        "width_m": gap, "length_m": left + right, "door_rooms_m": [[left, width], [right, w]],
        "door_offset_y_m": offset, "door_thickness_m": thickness,
    }
    h = thickness / 2
    modules = [
        ["corridor", -left, -width / 2, -h, width / 2],
        ["door", -h, offset - gap / 2, h, offset + gap / 2],
        ["room", h, -w / 2, right, w / 2],
    ]
    return "doorway_variant", fields, modules, (entrance, exit_zone, [(a, b)]), start, goal, pairs, gap


def floorplan_candidate(width, trial, settings, env, lane):
    draw = _Draw(f"p1/v4|FP|{width:g}|{trial}")
    recipes = ("tee_room", "tee_room", "elbow", "door_room") if width == 1.2 else ("tee_room", "tee_room", "elbow")
    if trial >= 1000:
        recipes = (*recipes, "elbow", "elbow")
    recipe = draw.choice("recipe", recipes)
    if recipe == "tee_room":
        result = _tee(draw, width, lane, env)
    elif recipe == "elbow":
        result = _elbow(draw, width, lane)
    else:
        result = _door(draw, lane)
    world, fields, modules, zones, start, goal, pairs, bottleneck = result
    people = [_human(i, first, last, draw.uniform(f"human_{i}_speed_mps", 0.82, 1.10))
              for i, (first, last) in enumerate(pairs)]
    robot = _actor("robot", start, goal)
    robot["initial_pose"][2] = 0.0
    roster = [_actor(h["id"], a, b) for h, (a, b) in zip(people, pairs, strict=True)]
    check_endpoint_spacing(robot, roster, env.hw_by_human([h["id"] for h in people]),
                           env.limits.radius_m, settings["spawn_jitter_m"])
    room_id = f"w{round(width * 100):03d}"
    overrides = _overrides(fields)
    floor = {
        "schema_version": 1, "frame_id": "world", "length_unit": "m", "recipe": recipe,
        "world_id": world, "world_overrides": overrides,
        "modules_world_bounds_m": modules,
        "bottleneck_width_m": bottleneck,
        "width_nominal_m": min(FP_WIDTHS, key=lambda nominal: abs(nominal - bottleneck)),
        "robot_regions_world_bounds_m": list(zones[:2]),
        "human_regions_world_bounds_m": {h["id"]: region for h, region in zip(people, zones[2], strict=True)},
        "parameters": draw.record,
    }
    return Candidate(
        case_id=f"fp_{room_id}_v4_t{trial:03d}", pattern="FP", room_m=(bottleneck, fields["length_m"]),
        trial=trial, pillars_xy_m=[], robot_start=tuple(robot["initial_pose"]), robot_goal=goal,
        humans=people, params={"room_id": room_id, "floorplan": floor},
    )


@dataclass(frozen=True)
class CorridorV4(CorridorVariant):
    @property
    def case_id(self):
        return super().case_id.replace("_v2_", "_v4_")


@dataclass(frozen=True)
class Mg21CorridorV4(CorridorV4):
    """Keep each direction in its D13-A lane and retain its longitudinal order."""

    def adjust_roster(self, roster, width, env, lane_from_wall):
        from .scenarios import ExcludedCase, _head_count_rule

        robot, _ = super().adjust_roster((roster[0], []), width, env, lane_from_wall)
        p = self.parameters
        jitter = p["spawn_jitter_m"]
        lane = width / 2 - lane_from_wall - p["lane_inset_m"]
        x_limit = p["length_m"] / 2 - lane_from_wall - jitter - 0.05
        for count in p["people_count_order"]:
            if lane <= 0:
                break
            ids = [f"human_{i + 1:02d}" for i in range(count)]
            hw = env.hw_by_human(ids)
            people = []
            for direction, followers in ((1, ids[:2]), (-1, ids[2:])):
                if not followers:
                    continue
                follow_gap = 0.0
                if len(followers) == 2:
                    follow_gap = sum(hw[actor_id] for actor_id in followers) + 0.10 + 2 * jitter + p["gap_slack_m"]
                if direction > 0:
                    start = robot["initial_pose"][0] + p["forward_start_lead_m"]
                    goal = min(p["forward_goal_m"], x_limit - follow_gap)
                else:
                    start = p["counterflow_start_m"]
                    goal = max(p["counterflow_goal_m"], -x_limit)
                for offset, actor_id in enumerate(followers):
                    shift = direction * offset * follow_gap
                    y = -direction * lane
                    people.append(_actor(actor_id, (start + shift, y), (goal + shift, y)))
            if any(abs(person[field][0]) > x_limit for person in people for field in ("initial_pose", "goal")):
                continue
            if any(
                (person["goal"][0] - person["initial_pose"][0]) * (1 if i < 2 else -1) <= 0
                for i, person in enumerate(people)
            ):
                continue
            try:
                check_endpoint_spacing(robot, people, hw, env.limits.radius_m, jitter)
                # E1 is also run by the compiler after any E2 spawn repair. It is
                # checked here so a four-person draw can be retried with fewer people.
                _head_count_rule(self.card, width, self.width_nominal_m, (robot, people), self.human_speed_mps, env)
            except (ExcludedCase, Rejected):
                continue
            return robot, people
        raise Rejected("mg21_no_valid_formation")

    def validate_roster(self, roster, env, jitter):
        robot, people = roster
        check_endpoint_spacing(robot, people, env.hw_by_human([person["id"] for person in people]),
                               env.limits.radius_m, jitter)


@dataclass(frozen=True)
class WideCorridorV4(CorridorWorld):
    @property
    def case_id(self):
        return super().case_id.replace("_v3_", "_v4_")


@dataclass(frozen=True)
class JunctionV4(WideCorridorV4):
    def world_overrides(self):
        return (*super().world_overrides(),
                f"+worlds.intersection_center_x_m={self.parameters['intersection_center_x_m']}")

    def roster(self, width, lane_from_wall):
        p = self.parameters
        lateral = (width / 2 - lane_from_wall) * 0.65
        x = p["intersection_center_x_m"]
        robot = _actor("robot", (x - p["robot_approach_m"], p["robot_lateral_m"] * lateral),
                       (x + p["robot_exit_m"], p["robot_lateral_m"] * lateral))
        human = _actor("human_01", (x + p["human_start_fraction"] * lateral, -p["human_start_m"]),
                       (x + p["human_goal_fraction"] * lateral, p["human_goal_m"]))
        return robot, [human]


def corridor_v4(card, width, interaction, trial, settings, rules):
    if width > 2.1 and card in ("FA", "OT", "MG"):
        wide = corridor_world(card, width, interaction, 10_000 + trial, settings, rules)
        return WideCorridorV4(card, width, interaction, trial, wide.parameters)
    draw = _Draw(f"p1/v4|{card}|{width:g}|{interaction}|{trial}")
    speeds = settings["human_preferred_speed_mps"]
    speed = speeds.get(interaction, speeds["default"])
    draw.uniform("human_speed_mps", max(0.7, speed - 0.10), min(1.3, speed + 0.10))
    if card == "IN":
        arm = draw.uniform("length_m", 3.5, 6.0)
        draw.record["minimum_people"] = 1
        x = draw.uniform("intersection_center_x_m", -0.9, 0.9)
        approach = draw.uniform("human_start_m", 2.45, arm - 0.25)
        speed = draw.record["human_speed_mps"]
        draw.uniform("robot_approach_m", 1.15, min(0.57 * approach / speed, arm + x - 0.35))
        draw.uniform("robot_exit_m", 1.65, min(4.3, arm - x - 0.35))
        draw.uniform("human_goal_m", 2.25, arm - 0.25)
        for key in ("robot_lateral_m", "human_start_fraction", "human_goal_fraction"):
            draw.uniform(key, -1.0, 1.0)
        draw.record["main_route_crossing_fraction"] = (
            draw.record["robot_approach_m"] / (draw.record["robot_approach_m"] + draw.record["robot_exit_m"])
        )
        return JunctionV4(card, width, interaction, trial, draw.record)
    if card == "ND":
        delay = draw.uniform("arrival_shift_s", -1.7, 2.0)
        draw.record["departure_delay_s"] = max(0.0, round(delay / 0.1) * 0.1)
        draw.uniform("door_thickness_m", 0.10, 0.25)
        draw.uniform("door_offset_y_m", -1.0, 1.0)
        draw.record["door_rooms_m"] = [
            [draw.uniform(f"{side}_length_m", 4.25, 7.5), draw.uniform(f"{side}_width_m", 4.2, 6.4)]
            for side in ("left", "right")
        ]
        draw.uniform("robot_start_distance_m", 1.7, 3.5)
        draw.uniform("robot_goal_distance_m", 2.1, 3.7)
        draw.uniform("human_start_distance_m", 0.9, 2.75)
        draw.uniform("human_goal_distance_m", 2.8, 3.9)
        draw.record["waiting_offset_y_m"] = (-1 if draw.record["door_offset_y_m"] > 0 else 1) * draw.uniform(
            "waiting_offset_m", 0.85, 1.5
        )
        draw.record["try_two_people"] = width >= 2.1 and draw.u("two_walkers") < 0.25
    elif card == "MG" and width == 2.1:
        draw.uniform("length_m", 12.0, 22.0)
        draw.uniform("robot_start_shift_m", -1.0, 0.85)
        draw.uniform("robot_goal_shift_m", -0.85, 0.8)
        draw.uniform("forward_start_lead_m", 0.95, 1.45)
        draw.uniform("forward_goal_m", 3.75, 4.35)
        draw.uniform("counterflow_start_m", -1.45, -0.7)
        draw.uniform("counterflow_goal_m", -4.55, -3.7)
        draw.uniform("gap_slack_m", 0.08, 0.23)
        draw.uniform("lane_inset_m", 0.014, 0.034)
        low, high = rules["worlds"]["MG_WIDE"]["people"]
        requested = draw.integer("requested_people", low, high)
        draw.record["people_count_order"] = [requested, *sorted(
            range(low, requested), key=lambda count: draw.u(f"fallback_people_{count}"),
        )]
        draw.record["spawn_jitter_m"] = settings["spawn_jitter_m"]
        return Mg21CorridorV4(card, width, interaction, trial, draw.record)
    else:
        draw.uniform("length_m", 9.2 if card == "BC" else 10.0, 15.8 if card == "BC" else 22.0)
        draw.uniform("robot_start_shift_m", -1.15, 1.0)
        draw.uniform("robot_goal_shift_m", -0.85, 0.8)
        draw.uniform("human_start_shift_m", -0.5, 0.55)
        if card == "BC":
            draw.uniform("turn_length_m", 4.0, 6.8)
            draw.uniform("bay_center_x_m", -3.35, -1.25)
    return CorridorV4(card, width, interaction, trial, draw.record)


def small_circle(trial, settings, env):
    draw = _Draw(f"p1/v4|OS_CIRCLE|6x8|{trial}")
    room = (6.0, draw.uniform("length_m", 7.5, 8.5))
    n = draw.choice("people_count", (3, 3, 4, 5))
    jitter = settings["spawn_jitter_m"]
    start, goal, pairs = _circle(draw, n, room, {"radius_m": (2.0, 2.0), "endpoint_jitter_m": 0.5}, jitter)
    robot = _actor("robot", start, goal)
    humans = [_human(i, a, b, draw.uniform(f"speed_{i}_mps", 0.8, 1.12)) for i, (a, b) in enumerate(pairs)]
    people = [_actor(h["id"], a, b) for h, (a, b) in zip(humans, pairs, strict=True)]
    check_endpoint_spacing(robot, people, env.hw_by_human([h["id"] for h in humans]), env.limits.radius_m, jitter)
    return Candidate(case_id=f"os_circle_6x8_v4_t{trial:03d}", pattern="OS_CIRCLE", room_m=room,
                     trial=trial, pillars_xy_m=[], robot_start=tuple(robot["initial_pose"]),
                     robot_goal=goal, humans=humans, params={"room_id": "6x8", "room_nominal_m": [6, 8], **draw.record})


def converge_v4(room, trial, settings, env):
    draw = _Draw(f"p1/v4|OS_CONVERGE|{room[0]:g}x{room[1]:g}|{trial}")
    width = room[0] + draw.uniform("width_delta_m", -0.45, 0.45)
    length = room[1] + draw.uniform("length_delta_m", -0.45, 0.45)
    hx, hy = length / 2, width / 2
    start = _sample(draw, "west_entrance", (-hx + 0.62, -0.47 * hy, -hx + 1.15, -0.25 * hy))
    goal = _sample(draw, "east_entrance", (hx - 1.15, -0.47 * hy, hx - 0.62, -0.25 * hy))
    x = draw.uniform("group_centre_x_m", -0.32, 0.32)
    y = draw.uniform("group_centre_y_m", 0.22 * hy, 0.36 * hy)
    slots = [(x - 1.12, y), (x, y + 0.93), (x + 1.12, y)]
    sources = [
        (-hx + 0.70, hy - 1.18, -hx + 1.10, hy - 0.72),
        (-0.42, hy - 0.98, 0.42, hy - 0.62),
        (hx - 1.10, hy - 1.18, hx - 0.70, hy - 0.72),
    ]
    sinks = [
        (-hx + 0.70, -hy + 0.72, -hx + 1.10, -hy + 1.18),
        (1.45, hy - 0.98, 1.95, hy - 0.62),
        (hx - 1.10, -hy + 0.72, hx - 0.70, -hy + 1.18),
    ]
    people, arrivals = [], []
    for i, (src, dst, meeting) in enumerate(zip(sources, sinks, slots, strict=True)):
        a, b = _sample(draw, f"waiting_{i}", src), _sample(draw, f"leave_{i}", dst)
        speed = draw.uniform(f"speed_{i}_mps", 0.82, 1.02)
        h = _human(i, a, b, speed)
        h["yaw"] = _actor(h["id"], a, meeting)["initial_pose"][2]
        h["group_id"] = "group_01"
        arrivals.append(dist(a, meeting) / speed)
        h["legs"].insert(0, {"target_xy_m": meeting, "depart_s": 0.0})
        people.append(h)
    arrived = max(arrivals)
    dwell = draw.uniform("dwell_s", 2.0, 3.6)
    for h, travel in zip(people, arrivals, strict=True):
        h["legs"][0]["depart_s"] = round(arrived - travel, 6)
        h["legs"][1]["depart_s"] = round(arrived + dwell, 6)
    robot = _actor("robot", start, goal)
    roster = [_actor(h["id"], h["start"], h["legs"][-1]["target_xy_m"]) for h in people]
    check_endpoint_spacing(robot, roster, env.hw_by_human([h["id"] for h in people]),
                           env.limits.radius_m, settings["spawn_jitter_m"])
    room_id = f"{room[0]:g}x{room[1]:g}"
    return _tag(Candidate(
        case_id=f"os_converge_{room_id}_v4_t{trial:03d}", pattern="OS_CONVERGE",
        room_m=(width, length), trial=trial, pillars_xy_m=[], robot_start=tuple(robot["initial_pose"]),
        robot_goal=goal, humans=people,
        params={"room_id": room_id, "room_nominal_m": list(room), **draw.record},
    ))
