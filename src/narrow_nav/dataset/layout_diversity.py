"""D-LAYOUT geometry draws and static layout comparison for catalog p1/v2."""

from __future__ import annotations

import json
from dataclasses import dataclass
from math import dist, floor, pi

import numpy as np
from shapely import contains_xy

from .env_rules import nominal_width
from .human_lanes import free_space_polygon
from .open_space import _Draw

ND_COUNTEREXAMPLE = "nd_doorway_centerline_counterexample_w090"


def cell_key(case):
    return case["scenario_card_id"], nominal_width(case), case.get("os_pattern", "")


@dataclass(frozen=True)
class CorridorVariant:
    card: str
    width_nominal_m: float
    interaction: str
    trial: int
    parameters: dict

    @property
    def case_id(self):
        return f"{self.card.lower()}_{self.interaction}_w{round(self.width_nominal_m * 100):03d}_v2_t{self.trial:03d}"

    @property
    def human_speed_mps(self):
        return self.parameters["human_speed_mps"]

    @property
    def doorway_y(self):
        return self.parameters.get("door_offset_y_m", 0.0)

    def world_overrides(self):
        p = self.parameters
        if self.card == "ND":
            fields = {
                key: p[key]
                for key in ("door_rooms_m", "door_offset_y_m", "door_thickness_m")
            }
            fields["length_m"] = sum(room[0] for room in p["door_rooms_m"])
        else:
            fields = {"length_m": p["length_m"]}
            if self.card == "BC":
                fields.update(
                    turn_length_m=p["turn_length_m"],
                    passing_bay_center_x_m=p["bay_center_x_m"],
                )
        return tuple(
            f"worlds.{key}={json.dumps(value)}" for key, value in fields.items()
        )

    def adjust_roster(self, roster, width, env, lane_from_wall):
        robot, people = roster
        p = self.parameters
        if self.card == "ND":
            y = self.doorway_y
            robot["initial_pose"] = [
                -p["robot_start_distance_m"],
                y + p["waiting_offset_y_m"],
                0.0,
            ]
            robot["goal"] = [p["robot_goal_distance_m"], y]
            first = people[0]
            first["initial_pose"] = [p["human_start_distance_m"], y, -pi]
            first["goal"] = [-p["human_goal_distance_m"], y]
            if p["try_two_people"]:
                hws = env.hw_by_human(["human_01", "human_02"])
                if width >= env.w_multi_min(list(hws.values())):
                    lane = (sum(hws.values()) + env.planning_margin_m) / 2 + 0.02
                    if lane <= width / 2 - lane_from_wall:
                        sweep = (
                            lane
                            + max(hws.values())
                            + env.limits.radius_m
                            + env.planning_margin_m
                        )
                        offset = max(abs(p["waiting_offset_y_m"]), sweep + 0.05)
                        robot["initial_pose"][1] = y + (
                            offset if p["waiting_offset_y_m"] > 0 else -offset
                        )
                        first["initial_pose"][1] += lane
                        first["goal"][1] += lane
                        people.append(
                            {
                                "id": "human_02",
                                "initial_pose": [
                                    -p["human_goal_distance_m"],
                                    y - lane,
                                    0.0,
                                ],
                                "goal": [p["human_start_distance_m"], y - lane],
                            }
                        )
            return robot, people

        robot["initial_pose"][0] += p["robot_start_shift_m"]
        if self.card == "BC":
            turn_shift = (p["length_m"] - 10.0) / 2
            robot["goal"][0] += turn_shift
            robot["goal"][1] += p["robot_goal_shift_m"]
            people[0]["initial_pose"][0] += turn_shift
            people[0]["initial_pose"][1] += p["human_start_shift_m"]
        else:
            robot["goal"][0] += p["robot_goal_shift_m"]
            for person in people:
                person["initial_pose"][0] += p["human_start_shift_m"]
        return robot, people


def corridor_variant(card, width, interaction, trial, settings):
    draw = _Draw(f"p1/v2|{card}|{width:g}|{interaction}|{trial}")
    speeds = settings["human_preferred_speed_mps"]
    speed = speeds.get(interaction, speeds["default"])
    drawn_speed = draw.uniform(
        "human_speed_mps", max(0.7, speed - 0.1), min(1.3, speed + 0.1)
    )
    if card == "ND":
        # Earlier arrivals are authored through a closer spawn, later ones through the
        # existing cooperative departure schedule. NC keeps its existing immediate motion.
        arrival_shift = draw.uniform("arrival_shift_s", -1.5, 1.5)
        draw.record["departure_delay_s"] = max(0.0, round(arrival_shift / 0.1) * 0.1)
        draw.uniform("door_thickness_m", 0.15, 0.40)
        draw.uniform("door_offset_y_m", -0.65, 0.65)
        draw.record["door_rooms_m"] = [
            [
                draw.uniform(f"{side}_room_length_m", 4.5, 5.5),
                draw.uniform(
                    f"{side}_room_width_m", 4.8 + width - 1.7, 4.8 + width - 0.7
                ),
            ]
            for side in ("left", "right")
        ]
        draw.uniform("robot_start_distance_m", 2.05, 3.3)
        draw.uniform("robot_goal_distance_m", 2.05, 3.3)
        human_start = draw.uniform("human_start_distance_m", 1.85, 2.4)
        draw.record["human_start_distance_m"] = max(
            0.7, human_start + min(0.0, arrival_shift) * drawn_speed
        )
        draw.uniform("human_goal_distance_m", 3.1, 3.85)
        # Use the side of the aperture with more staging space.
        sign = -1 if draw.record["door_offset_y_m"] >= 0 else 1
        draw.record["waiting_offset_y_m"] = sign * draw.uniform(
            "waiting_offset_m", 0.85, 1.3
        )
        draw.record["try_two_people"] = width == 2.1 and draw.u("two_people") < 0.33
    else:
        baseline = {"FA": 12.0, "BC": 10.0, "OT": 16.0, "MG": 14.0}[card]
        draw.uniform("length_m", baseline - 1.5, baseline + 1.5)
        draw.uniform("robot_start_shift_m", -0.7, 0.7)
        draw.uniform("robot_goal_shift_m", -0.7, 0.7)
        draw.uniform("human_start_shift_m", -0.4, 0.4)
        if card == "BC":
            draw.uniform("turn_length_m", 3.9, 5.0)
            draw.uniform("bay_center_x_m", -3.0, -1.8)
    return CorridorVariant(card, width, interaction, trial, draw.record)


def occupancy_cells(geometry, resolution):
    """Rasterize static occupancy at cell centres on a fixed world grid."""
    polygon = free_space_polygon(geometry["free_space_polygon_world_m"])
    x0, y0, x1, y1 = polygon.bounds
    xs = np.arange(floor(x0 / resolution), floor(x1 / resolution) + 1)
    ys = np.arange(floor(y0 / resolution), floor(y1 / resolution) + 1)
    inside = contains_xy(
        polygon, (xs[None, :] + 0.5) * resolution, (ys[:, None] + 0.5) * resolution
    )
    rows, cols = np.nonzero(inside)
    free = set(zip(xs[cols].tolist(), ys[rows].tolist(), strict=True))
    return free, (xs[0], ys[0], xs[-1], ys[-1])


def endpoints(case):
    robot = case["actors"]["robot"]
    return robot["pose_world_m_rad"][:2], robot["goal_world_m"]


def near_duplicate(raster, start_goal, others, *, iou, endpoint_distance):
    free, bounds = raster
    for other_raster, other_endpoints in others:
        if any(
            dist(a, b) >= endpoint_distance
            for a, b in zip(start_goal, other_endpoints, strict=True)
        ):
            continue
        other_free, other_bounds = other_raster
        # Common comparison window: union bounding rectangle plus one cell of
        # exterior occupancy on every side. Compute the occupied IoU by complement.
        x0, y0 = (min(a, b) for a, b in zip(bounds[:2], other_bounds[:2], strict=True))
        x1, y1 = (max(a, b) for a, b in zip(bounds[2:], other_bounds[2:], strict=True))
        area = (x1 - x0 + 3) * (y1 - y0 + 3)
        common = len(free & other_free)
        if (area - len(free) - len(other_free) + common) / (area - common) > iou:
            return True
    return False
