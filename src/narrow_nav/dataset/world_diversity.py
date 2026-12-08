"""Hash-authored D-WORLD candidates. Qualification remains in the P1 compiler."""

from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations
from math import atan2, cos, dist, pi, sin, sqrt

from shapely.geometry import LineString, Point

from .open_space import Candidate, Rejected, _Draw


def _actor(entity_id, start, goal):
    yaw = atan2(goal[1] - start[1], goal[0] - start[0])
    if yaw == pi:
        yaw = -pi
    return {"id": entity_id, "initial_pose": [*start, yaw], "goal": list(goal)}


def check_endpoint_spacing(robot, people, hw, robot_radius, jitter):
    """Check each simultaneous endpoint set; spawn reserves the whole jitter envelope."""
    actors = [robot, *people]
    radii = {"robot": robot_radius, **hw}
    for key in ("initial_pose", "goal"):
        for a, b in combinations(actors, 2):
            ids = a["id"], b["id"]
            extra = sum(jitter for actor_id in ids if key == "initial_pose" and actor_id != "robot")
            if dist(a[key][:2], b[key][:2]) < sum(radii[i] for i in ids) + 0.10 + extra:
                raise Rejected(f"endpoint_separation: {key} {ids}")


@dataclass(frozen=True)
class CorridorWorld:
    card: str
    width_nominal_m: float
    interaction: str
    trial: int
    parameters: dict

    @property
    def case_id(self):
        return f"{self.card.lower()}_{self.interaction}_w{round(self.width_nominal_m * 100):03d}_v3_t{self.trial:03d}"

    @property
    def human_speed_mps(self):
        return self.parameters["human_speed_mps"]

    @property
    def doorway_y(self):
        return 0.0

    def world_overrides(self):
        return (f"worlds.length_m={self.parameters['length_m']}",)

    def roster(self, width, lane_from_wall):
        p = self.parameters
        if self.card == "IN":
            # A slightly oblique walking chord fits even in the 0.90 m nominal arm.
            lateral = (width / 2 - lane_from_wall) * 0.75
            robot = _actor("robot", (-p["robot_start_m"], 0), (p["robot_goal_m"], 0))
            human = _actor(
                "human_01",
                (lateral * p["human_start_fraction"], -p["human_start_m"]),
                (lateral * p["human_goal_fraction"], p["human_goal_m"]),
            )
            return robot, [human]

        robot = _actor("robot", (-4.0 + p["robot_start_shift_m"], 0), (4.0 + p["robot_goal_shift_m"], 0))
        lane = width / 2 - lane_from_wall - 0.04
        people = []
        for i in range(p["people_count"]):
            flow = p["directions"][i]
            side = p["sides"][i]
            if self.card == "OT":
                lead = {"following": 1.45, "robot_overtaking": 1.25, "pedestrian_overtaking": -1.0}
                x = robot["initial_pose"][0] + lead[self.interaction] + i * 1.05
                floor_limit = -p["length_m"] / 2 + lane_from_wall + 0.2
                x = max(x, floor_limit)
                gx = min(3.05 + i * 0.82, p["length_m"] / 2 - lane_from_wall - 0.10)
                y = 0.0 if self.interaction == "following" else side * lane
            else:
                slot = i // 2 if self.card == "FA" or p["mixed_flow"] else i
                x = flow * (-2.8 + slot * 0.96)
                gx = flow * (1.25 + slot * 0.98)
                y = side * lane
            people.append(_actor(f"human_{i + 1:02d}", (x + p["spawn_shifts_m"][i], y), (gx, y)))
        return robot, people

    def validate_roster(self, roster, env, jitter):
        robot, people = roster
        if len(people) < self.parameters["minimum_people"]:
            raise Rejected("head_count_below_world_family_minimum")
        check_endpoint_spacing(
            robot, people, env.hw_by_human([p["id"] for p in people]), env.limits.radius_m, jitter
        )


def corridor_world(card, width, interaction, trial, settings, rules):
    family = "IN_JUNCTION" if card == "IN" else f"{card}_WIDE"
    draw = _Draw(f"p1/v3|{family}|{width:g}|{interaction}|{trial}")
    speed = settings["human_preferred_speed_mps"]
    nominal = speed.get(interaction, speed["default"])
    draw.uniform("human_speed_mps", max(0.7, nominal - 0.1), min(1.3, nominal + 0.1))
    low, high = rules["worlds"][family]["people"]
    p = draw.record
    p["minimum_people"] = low
    if card == "IN":
        draw.uniform("length_m", 3.9, 5.0)
        draw.uniform("robot_start_m", 1.15, 1.85)
        draw.uniform("robot_goal_m", 2.0, 3.0)
        draw.uniform("human_start_m", 2.85, 3.45)
        draw.uniform("human_goal_m", 2.45, 3.55)
        draw.uniform("human_start_fraction", -1.0, 1.0)
        draw.uniform("human_goal_fraction", -1.0, 1.0)
    else:
        draw.uniform("length_m", *rules["wide_length_m"])
        draw.uniform("robot_start_shift_m", 0.0, 0.7)
        draw.uniform("robot_goal_shift_m", -0.7, 0.0)
        n = draw.integer("people_count", low, high)
        mixed = card == "FA" or (card == "MG" and draw.u("mixed") < 0.65)
        first = -1 if card == "FA" else 1
        p["mixed_flow"] = mixed
        p["directions"] = [first * (-1 if mixed and i % 2 else 1) for i in range(n)]
        p["sides"] = [1 if (card == "MG" and not mixed) or i % 2 == 0 else -1 for i in range(n)]
        p["spawn_shifts_m"] = [draw.uniform(f"spawn_shift_{i}_m", -0.4, 0.4) for i in range(n)]
    return CorridorWorld(card, width, interaction, trial, p)


def _human(index, start, goal, speed):
    actor = _actor(f"human_{index + 1:02d}", start, goal)
    return {
        "id": actor["id"], "start": start, "yaw": actor["initial_pose"][2],
        "legs": [{"target_xy_m": goal, "depart_s": 0.0}], "speed_mps": speed, "group_id": None,
    }


def _radius_point(radius, angle):
    return radius * cos(angle), radius * sin(angle)


def _circle(draw, count, room, rules, spawn_jitter):
    minimum, maximum = rules["radius_m"]
    cap = min(maximum, (min(room) - 2.0) / 2)
    if cap < minimum:
        raise Rejected("circle_radius_below_minimum_for_room")
    radius = draw.uniform("radius_m", minimum, cap)
    angle = draw.uniform("rotation_rad", 0, 2 * pi)
    start, goal = _radius_point(radius, angle), _radius_point(radius, angle + pi)
    # Offsetting both ends tangentially staggers the straight chords near the
    # centre while retaining antipodal nominal destinations. Unperturbed
    # diameters would put every NC walker at the centre at the same instant.
    phase = draw.uniform("human_phase_rad", 0, 2 * pi / count)
    handedness = 1 if draw.u("tangent_direction") < 0.5 else -1
    pairs = []
    for i in range(count):
        theta = angle + phase + 2 * pi * i / count
        x, y = _radius_point(radius, theta)
        extent = sqrt(rules["endpoint_jitter_m"] ** 2 - spawn_jitter ** 2)
        a, b = _radius_point(draw.uniform(f"offset_{i}_m", extent * 0.92, extent), theta + handedness * pi / 2)
        pairs.append(((x + a, y + b), (-x + a, -y + b)))
    return start, goal, pairs



def _walkers_min_distance(first, second):
    """Closest point of two straight, unit-speed trajectories, held at each goal."""
    a, b = first
    c, d = second
    lengths = dist(a, b), dist(c, d)

    def relative(t):
        u, v = min(t / lengths[0], 1), min(t / lengths[1], 1)
        return tuple(x + u * (y - x) - p - v * (q - p)
                     for x, y, p, q in zip(a, b, c, d, strict=True))

    before, between, after = relative(0), relative(min(lengths)), relative(max(lengths))
    line = LineString((before, between, after))
    return line.distance(Point(0, 0))

def _square(draw, count, room, rules, clearance, hw, robot_radius, jitter):
    width, length = room
    hx, hy = length / 2, width / 2
    start = (-hx + clearance + draw.u("start_x"), (hy - clearance) * (2 * draw.u("start_y") - 1))
    goal = (hx - clearance - draw.u("goal_x"), (hy - clearance) * (2 * draw.u("goal_y") - 1))
    path = LineString((start, goal))
    midpoint = path.interpolate(0.5, normalized=True)

    def point(label):
        return (
            (hx - clearance) * (2 * draw.u(f"{label}_x") - 1),
            (hy - clearance) * (2 * draw.u(f"{label}_y") - 1),
        )

    pairs = []
    for i in range(count):
        # The crossing subset uses conditional hash sampling within the room.
        for probe in range(32):
            a, b = point(f"spawn_{i}_{probe}"), point(f"goal_{i}_{probe}")
            line = LineString((a, b))
            crossing = line.crosses(path) and line.intersection(path).distance(midpoint) <= rules["crossing_radius_m"]
            if i < rules["min_crossings"] and not crossing:
                continue
            if dist(a, start) < hw[i] + robot_radius + 0.10 + jitter or dist(b, goal) < hw[i] + robot_radius + 0.10:
                continue
            if line.length < 0.8 or any(
                _walkers_min_distance((a, b), pair) < hw[i] + hw[j] + 0.10 + 2 * jitter
                for j, pair in enumerate(pairs)
            ):
                continue
            pairs.append((a, b))
            break
        else:
            raise Rejected("square_missing_central_crossings")
    return start, goal, pairs


def open_space_world(pattern, room_m, trial, settings, rules, env, *, seed_namespace="p1/v3"):
    room_id = f"{room_m[0]:g}x{room_m[1]:g}"
    draw = _Draw(f"{seed_namespace}|{pattern}|{room_id}|{trial}")
    spec = rules["worlds"][pattern]
    room = (
        room_m[0] + draw.uniform("width_delta_m", 0.0 if pattern == "OS_CIRCLE" and room_m[0] == 8 else -0.5, 0.5),
        room_m[1] + draw.uniform("length_delta_m", -0.5, 0.5),
    )
    if pattern == "OS_CIRCLE":
        # Three to five walkers can more often maintain clearance around the centre.
        # Retain 6–8 among the candidates and let the native replay decide eligibility.
        n = draw.choice("people_count", (3, 3, 3, 3, 4, 4, 5, 6, 7, 8))
    else:
        n = draw.integer("people_count", *spec["people"])
    os_rules = settings["d_env"]["open_space"]
    if pattern == "OS_CIRCLE":
        start, goal, pairs = _circle(draw, n, room, spec, settings["spawn_jitter_m"])
    else:
        ids = [f"human_{i + 1:02d}" for i in range(n)]
        start, goal, pairs = _square(
            draw, n, room, spec, os_rules["robot_wall_clearance_m"],
            list(env.hw_by_human(ids).values()), env.limits.radius_m, settings["spawn_jitter_m"],
        )
    if dist(start, goal) < os_rules["robot_min_straight_m"]:
        raise Rejected("robot_start_goal_below_minimum")
    speed = draw.uniform("group_speed_mps", *os_rules["group_speed_mps"])
    jitter = os_rules["member_speed_jitter_mps"]
    humans = [
        _human(i, a, b, draw.uniform(f"speed_{i}_mps", max(0.6, speed - jitter), min(1.2, speed + jitter)))
        for i, (a, b) in enumerate(pairs)
    ]
    robot = _actor("robot", start, goal)
    people = [_actor(h["id"], a, b) for h, (a, b) in zip(humans, pairs, strict=True)]
    check_endpoint_spacing(robot, people, env.hw_by_human([h["id"] for h in humans]), env.limits.radius_m, settings["spawn_jitter_m"])
    return Candidate(
        case_id=f"os_{pattern[3:].lower()}_{room_id}_v3_t{trial:03d}",
        pattern=pattern, room_m=room, trial=trial, pillars_xy_m=[],
        robot_start=tuple(robot["initial_pose"]), robot_goal=goal, humans=humans,
        params={"room_id": room_id, "room_nominal_m": list(room_m), **draw.record},
    )
