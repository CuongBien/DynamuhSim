"""Build and qualify provisional P1 scenario templates against MuJoCo collision geometry."""

import hashlib
import json
import subprocess
from collections import defaultdict
from importlib.metadata import version
from itertools import combinations, pairwise
from math import ceil, dist, isclose, pi
from pathlib import Path

from omegaconf import OmegaConf, read_write
from shapely.geometry import LineString, Polygon

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.validation import finite, positive
from narrow_nav.evaluation.scenario_cards import CARD_IDS, compile_plan, fingerprint
from narrow_nav.humans.jupedsim_bridge.geometry import build_walkable
from narrow_nav.simulation.configuration import compose_config, validate_scene_config
from narrow_nav.simulation.geometry_inspector import inspect_actors, inspect_world
from narrow_nav.simulation.world_builder import build_world

from .cooperation import NONCOOPERATIVE_CLASS, NONCOOPERATIVE_ENGINE
from .env_rules import (
    RouteLeg,
    counterflow_lane_violations,
    load_env_quantities,
    max_shared_cross_section,
    nominal_track,
)
from .geometry import (
    BUFFER_GUARD_M,
    TOLERANCE_M,
    Footprint,
    centre_space,
    centreline_order_proof,
    pair_clearance,
    shortest_path,
    survey_sections,
    timed_route,
)
from .human_articulation_profile import (
    episode_wall_margin,
    human_lane_from_wall,
    load_profile,
)
from .human_lanes import case_human_endpoints, check_human_endpoints
from .master_plan import GENERATOR_VERSION
from .solvability import case_problem, noncooperative_wall_blocked, solve_case

PBL6_WIDTHS_M = (0.9, 1.2, 1.5, 1.7, 1.9, 2.1)


def _source_hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _actor(entity_id, x, y, goal_x, goal_y, yaw=0.0):
    return {"id": entity_id, "initial_pose": [x, y, yaw], "goal": [goal_x, goal_y]}


# Legacy human-lane distance from the wall (r + 0.08 m); profiles without an articulated-human
# profile keep it so their catalogs are unchanged.
LEGACY_HUMAN_LANE_FROM_WALL_M = 0.33


class ExcludedCase(Exception):
    """A versioned exclusion of one Card x width cell (D-ENV): recorded, never compiled."""

    def __init__(self, reason, details):
        super().__init__(reason)
        self.reason = reason
        self.details = details


def _roster(
    code, interaction, width, human_lane_from_wall=LEGACY_HUMAN_LANE_FROM_WALL_M, width_nominal=None
):
    # Roster identity (FA second human, MG head count) follows the nominal width; geometry
    # (lanes) follows the actual, possibly widened, width (D-ENV E2/E3).
    nominal = width if width_nominal is None else width_nominal
    lane = min(0.36, width / 2 - 0.33)
    # D13-PROD lane rule: human lanes keep r + wall margin + 1 mm from the walls; the robot
    # lane is unchanged.
    hlane = min(0.36, width / 2 - human_lane_from_wall)
    if code == "FA":
        robot = _actor("robot", -3.0, -lane, 3.0, -lane)
        people = [_actor("human_01", 2.6, hlane, -4.0, hlane, -pi)]
        if nominal == PBL6_WIDTHS_M[0]:
            people.append(_actor("human_02", 3.6, hlane, -3.0, hlane, -pi))
        return robot, people
    if code == "ND":
        waiting_y = -0.9 if interaction == "doorway_wait" else 0.0
        return (
            _actor("robot", -2.65, waiting_y, 2.65, 0),
            [_actor("human_01", 1.85, 0, -3.75, 0, -pi)],
        )
    if code == "BC":
        turn_x = 5.0 - width / 2
        return (
            _actor("robot", 0.85, -lane, turn_x + lane / 2, 2.7),
            [_actor("human_01", turn_x - hlane / 2, 3.65, 1.75, hlane, -pi / 2)],
        )
    if code == "IN":
        return (
            _actor("robot", -1.65, 0, 2.65, 0),
            [_actor("human_01", 0, -3.1, 0, 3.1, pi / 2)],
        )
    if code == "OT":
        if interaction == "following":
            robot = _actor("robot", -2.5, 0, 2.6, 0)
            human = _actor("human_01", -1, 0, 3.8, 0)
        elif interaction == "pedestrian_overtaking":
            robot = _actor("robot", -2.0, -lane, 2.5, -lane)
            human = _actor("human_01", -3.25, hlane, 4.7, hlane)
        else:
            robot = _actor("robot", -2.4, -lane, 4.2, -lane)
            human = _actor("human_01", -1.4, hlane, 3.8, hlane)
        return robot, [human]
    if code == "MG":
        count = 3 + PBL6_WIDTHS_M.index(nominal) % 3
        lane = width / 2 - human_lane_from_wall
        robot = _actor("robot", -4.0, 0, 4.0, 0)
        people = [
            _actor("human_01", -2.9, -lane, 4.0, -lane),
            _actor("human_02", -2.05, -lane, 4.85, -lane),
            *(
                _actor(
                    f"human_{index:02d}",
                    -1.1 + (index - 3) * 0.95,
                    lane,
                    -4.1 + (index - 3) * 0.75,
                    lane,
                    -pi,
                )
                for index in range(3, count + 1)
            ),
        ]
        return robot, people
    raise ValueError(f"unsupported Scenario Card {code}")


def _runtime_config(
    repo,
    card,
    binding,
    interaction,
    width,
    backend,
    human_speed,
    human_lane_from_wall=LEGACY_HUMAN_LANE_FROM_WALL_M,
    roster=None,
    width_nominal=None,
    layout_variant=None,
):
    code = card["id"][:2]
    # Reuse the world selection and Card scenario binding only. Historical commands,
    # aperture and density are deliberately confined to the locked 08F fixtures.
    world_mount = tuple(
        item
        for item in binding["overrides"]
        if item.startswith(
            (
                "worlds=",
                "worlds.length_m=",
                "worlds.passing_bay_width_m=",
                "worlds.passing_bay_center_x_m=",
                "corridor_width=",
                "scenarios.id=",
            )
        )
    )
    if not any(item == f"scenarios.id={card['runtime_id']}" for item in world_mount):
        raise ValueError(f"benchmark runtime ID disagrees with {card['id']}")
    width_override = (
        f"corridor_width.width_m={width}"
        if code in ("ND", "IN")
        else f"worlds.width_m={width}"
    )
    if layout_variant is not None:
        world_fields = layout_variant.world_overrides()
        if code == "ND":
            width_override = f"worlds.width_m={width}"
            world_mount = tuple(
                "worlds=doorway_variant" if item.startswith("worlds=") else item
                for item in world_mount
                if not item.startswith("corridor_width=")
            )
        elif code == "IN":
            width_override = f"worlds.width_m={width}"
            world_mount = tuple(
                "worlds=d_world_intersection" if item.startswith("worlds=") else item
                for item in world_mount
                if not item.startswith("corridor_width=")
            )
        world_mount = (*world_mount, *world_fields)
    robot, people = roster or _authored_roster(
        code, interaction, width, width_nominal, human_lane_from_wall, layout_variant, env=None
    )

    def actor_override(actor):
        fields = ",".join(
            f"{key}:{json.dumps(value) if not isinstance(value, str) else value}"
            for key, value in actor.items()
        )
        return "{" + fields + "}"

    speed_field = "speed_mps" if backend == "orca" else "desired_speed"
    return compose_config(
        repo / "configs",
        overrides=(
            *world_mount,
            width_override,
            f"humans={backend}",
            "robots=mecanum_robot",
            "simulation.observation_sensors=[]",
            "simulation.human_visuals=proxy",
            f"scenarios.robot={actor_override(robot)}",
            f"scenarios.humans=[{','.join(actor_override(person) for person in people)}]",
            f"humans.{speed_field}={human_speed}",
        ),
    )


def _authored_roster(code, interaction, width, nominal, lane, variant, env):
    if variant is not None and hasattr(variant, "roster"):
        return variant.roster(width, lane)
    roster = _roster(code, interaction, width, lane, nominal)
    return variant.adjust_roster(roster, width, env, lane) if variant is not None and env is not None else roster


def _routes(code, interaction, actors, doorway_y=0.0):
    routes = {
        actor.entity_id: [(actor.pose.x, actor.pose.y), (actor.goal.x, actor.goal.y)]
        for actor in actors
    }
    r, h = routes[actors[0].entity_id], routes[actors[1].entity_id]
    if interaction == "doorway_wait":
        r.insert(1, (-0.85, doorway_y))
    elif code == "BC":
        r.insert(1, (r[-1][0], r[0][1]))
        h.insert(1, (h[0][0], h[-1][1]))
    return routes


def _surveys(code, routes, walkable, doorway_y=0.0, crossing_x=0.0):
    robot, human = tuple(routes.values())[:2]
    if code == "BC":
        return [
            survey_sections(walkable, "approach", 0, (robot[0][0], robot[1][0]), 0.0),
            survey_sections(walkable, "turn_exit", 1, (0.0, robot[-1][1]), robot[1][0]),
        ]
    limit = [p[0] for p in robot]
    spans = [
        survey_sections(
            walkable,
            "doorway" if code == "ND" else "main",
            0,
            (min(limit), max(limit)),
            doorway_y,
        )
    ]
    if code == "IN":
        spans.append(
            survey_sections(walkable, "cross_arm", 1, (human[0][1], human[-1][1]), crossing_x)
        )
    return spans


def _scene_checks(actors, footprints, spaces, polygon, routes, margin, max_jitter):
    """Check endpoints separately, every fixed-yaw sweep and seeded start bounds."""
    paths, jitter, starts = {}, {}, {}
    for actor in actors:
        actor_id = actor.entity_id
        points = routes[actor_id]
        footprint = footprints[actor_id]
        physical_space = centre_space(polygon, footprint.radius_m)
        path = shortest_path(physical_space, points[0], points[-1])
        if path is None:
            raise ValueError(f"{actor_id} lacks a static actor route")
        yaw = actor.pose.yaw
        for xy in (points[0], points[-1]):
            if not polygon.contains(footprint.at(xy, yaw)):
                raise ValueError(f"{actor_id} has invalid spawn or goal footprint")

        def min_wall_clearance(polyline, radius_m):
            return min(
                LineString((a, b)).distance(polygon.boundary) - radius_m
                for a, b in pairwise(polyline)
            )

        wall_slack = min_wall_clearance(path, footprint.radius_m)
        if wall_slack <= TOLERANCE_M or not all(
            polygon.contains(footprint.sweep(a, b, yaw)) for a, b in pairwise(path)
        ):
            raise ValueError(
                f"{actor_id} reference path fails swept clearance ({wall_slack:.6g} m)"
            )
        nominal_sweeps = min_wall_clearance(
            points, footprint.radius_m
        ) > margin + TOLERANCE_M and all(
            spaces[actor_id].covers(LineString((a, b)))
            and polygon.contains(footprint.sweep(a, b, yaw))
            for a, b in pairwise(points)
        )
        paths[actor_id] = {
            "static_shortest_path_xy_m": path,
            "static_shortest_path_m": sum(dist(a, b) for a, b in pairwise(path)),
            "static_path_lower_bound_m": dist(points[0], points[-1]),
            "static_path_min_wall_clearance_m": wall_slack,
            "interaction_route_xy_m": points,
            "interaction_route_swept_clear": nominal_sweeps,
            "planning_radius_m": footprint.radius_m + margin,
        }
        starts[actor_id] = footprint.at(points[0], yaw)
        # Robot spawn immutable (so its SPL reference is invariant). Actor offsets
        # shorten a validated first leg; no change to endpoints or to no-pass proof.
        jitter[actor_id] = (
            min(max_jitter, dist(*points[:2]) / 2)
            if (actor is not actors[0] and nominal_sweeps)
            else 0.0
        )
    for a, b in combinations(starts, 2):
        if starts[a].distance(starts[b]) <= TOLERANCE_M:
            raise ValueError(f"{a}/{b} have overlapping spawn footprints")
        # Native runtime also checks its guard discs at reset. Bound displacement
        # by the sum of the maximum offsets, even when their directions differ.
        slack = dist(routes[a][0], routes[b][0]) - sum(
            footprints[actor_id].radius_m + jitter[actor_id] for actor_id in (a, b)
        )
        if slack <= TOLERANCE_M:
            raise ValueError(f"{a}/{b} are not separated across the spawn envelope")
    return paths, jitter


def _interaction_checks(
    code,
    interaction,
    routes,
    paths,
    footprints,
    jitter,
    settings,
    human_speed,
    timeout,
    walkable,
    speed_limits,
    crossing_x=0.0,
):
    robot, human = tuple(routes)[:2]
    params = settings["witness_speed_mps"]
    selected = params.get(interaction, {})
    speeds = {entity_id: selected.get("human", human_speed) for entity_id in routes}
    speeds[robot] = selected.get("robot", params["default_robot"])
    if interaction == "crossing":
        # Conflict design: both actors aim for the same arrival time at the crossing.
        speeds[robot] = speeds[human] * abs((routes[robot][0][0] - crossing_x) / routes[human][0][1])
    margin = settings["planning_margin_m"]
    if any(
        not 0
        < finite(speed, "witness speed")
        <= (speed_limits[0] if actor == robot else speed_limits[1])
        for actor, speed in speeds.items()
    ):
        raise ValueError("witness speed must be positive and within the runtime cap")

    result = {
        "classification": "UNKNOWN",
        "witness": None,
        "infeasibility_proof": None,
        "scope": "Fixed initial yaw, configured route family and effective speeds; no active reverse or bay search.",
        "robot_human_spawn_los_clear": walkable.covers(
            LineString((routes[robot][0], routes[human][0]))
        ),
    }
    if code == "BC":
        result["robot_turn_and_human_visible_at_robot_elbow"] = walkable.covers(
            LineString((routes[robot][1], routes[human][0]))
        )
    if interaction == "doorway_centerline_counterexample":
        proof = centreline_order_proof(
            tuple(routes.values()), tuple(footprints.values())
        )
        if proof is None:
            raise ValueError("doorway counterexample lacks an order proof")
        result.update(
            classification="INFEASIBLE_UNDER_DECLARED_CONSTRAINTS",
            infeasibility_proof=proof,
        )
        return result
    if not all(path["interaction_route_swept_clear"] for path in paths.values()):
        result["reason"] = (
            "At least one nominal interaction route lacks swept planning clearance."
        )
        return result

    radii = {
        actor: footprint.radius_m + margin for actor, footprint in footprints.items()
    }
    simultaneous = {
        actor: timed_route(points, speeds[actor]) for actor, points in routes.items()
    }
    direct_slack, direct_limit = pair_clearance(simultaneous, radii, jitter)
    result["simultaneous_min_pair_clearance_m"] = direct_slack
    result["simultaneous_limiting_pair"] = direct_limit
    candidates = [("SPATIALLY_FEASIBLE", simultaneous, 0.0)]
    if interaction in ("doorway_wait", "crossing", "blind_corner"):
        # Finishing first is sufficient for these fixtures. Retain the human
        # at goal for the rest of the proof, so neither actor can disappear.
        wait = simultaneous[human][-1][0]
        candidates.append(
            (
                "TEMPORALLY_FEASIBLE",
                {
                    **simultaneous,
                    robot: timed_route(routes[robot], speeds[robot], wait),
                },
                wait,
            )
        )
    for label, schedules, wait in candidates:
        slack, limiting = pair_clearance(schedules, radii, jitter)
        finish = max(samples[-1][0] for samples in schedules.values())
        if slack <= TOLERANCE_M or finish > timeout:
            continue
        result.update(
            classification=label,
            witness={
                "method": "piecewise_linear_centre_paths_continuous_pair_distance",
                "speeds_mps": speeds,
                "robot_wait_s": wait,
                "finish_s": finish,
                "actor_timed_paths_world": schedules,
                "min_pair_clearance_after_spawn_envelope_m": slack,
                "limiting_pair": limiting,
                "interpolation": "linear motion between waypoints, stationary before departure and after arrival",
            },
        )
        if interaction == "doorway_wait":
            human_start, human_end = routes[human]
            door_centre_at_s = abs(human_start[0]) / speeds[human]
            robot_start, approach, _ = routes[robot]
            result["witness"]["doorway"] = {
                "wait_xy_m": robot_start,
                "human_centre_crosses_at_s": door_centre_at_s,
                "human_staging_xy_m": human_end,
                "robot_centre_crosses_at_s": wait
                + (dist(robot_start, approach) + abs(approach[0])) / speeds[robot],
            }
        return result
    result["reason"] = (
        "No tested timed route has positive planning clearance within the timeout."
    )
    return result


def _shift_spawns(roster, shift_m):
    """D-ENV E2.3(a): move every human spawn ``shift_m`` along its route (negative = further
    back, i.e. later at the interaction); lanes and goals are unchanged."""
    robot, people = roster
    moved = []
    for person in people:
        (x, y, yaw), (gx, gy) = person["initial_pose"], person["goal"]
        length = dist((x, y), (gx, gy))
        ux, uy = (gx - x) / length, (gy - y) / length
        moved.append({**person, "initial_pose": [x + ux * shift_m, y + uy * shift_m, yaw]})
    return robot, moved


def _head_count_rule(code, width, width_nominal, roster, human_speed, env):
    """D-ENV E1 on the authored roster, with the real characters of the case.

    Below ``W_multi_min`` exactly one human moves (the first of the roster); MG then has no
    case (versioned exclusion ``corridor_below_multi_min``). Counter-flow lanes keep
    ``hw(a) + hw(b) + m`` apart."""
    robot, people = roster
    ids = [person["id"] for person in people]
    hws = env.hw_by_human(ids)
    start, goal = robot["initial_pose"][:2], robot["goal"]
    horizon = 2 + max(dist(p["initial_pose"][:2], p["goal"]) for p in people) / human_speed
    tracks = {
        p["id"]: nominal_track(p["initial_pose"][:2], [RouteLeg(tuple(p["goal"]))], human_speed, horizon)
        for p in people
    }
    shared = max_shared_cross_section(
        tracks, hws, start, (goal[0] - start[0], goal[1] - start[1])
    )
    w_multi = env.w_multi_min([hws[i] for i in shared])
    record = {
        "decision": "D-ENV 2026-12-06",
        "width_nominal_m": width_nominal,
        "width_actual_m": width,
        "width_delta_m": round(width - width_nominal, 9),
        "d_robot_m": env.d_robot_m,
        "planning_margin_m": env.planning_margin_m,
        "character_by_human": {h: env.character(k) for k, h in enumerate(ids)},
        "hw_by_human_m": hws,
        "shared_cross_section_humans": list(shared),
        "w_multi_min_m": w_multi,
        "multi_human_allowed": width >= w_multi - TOLERANCE_M,
        "roster_rule": "as_authored",
        "humans_removed": [],
    }
    if len(people) > 1 and not record["multi_human_allowed"]:
        if code == "MG":
            raise ExcludedCase("corridor_below_multi_min", record)
        record.update(roster_rule="single_mover", humans_removed=ids[1:])
        people = people[:1]
        record["hw_by_human_m"] = {ids[0]: hws[ids[0]]}
        record["character_by_human"] = {ids[0]: env.character(0)}
    elif len(people) > 1:
        lanes = counterflow_lane_violations(
            {p["id"]: [p["initial_pose"][:2], p["goal"]] for p in people},
            hws,
            env.planning_margin_m,
        )
        if lanes:
            raise ExcludedCase("counterflow_lanes_below_hw_sum", {**record, "violations": lanes})
    return (robot, people), record


def _compile_case(
    repo,
    settings,
    card,
    binding_id,
    binding,
    interaction,
    width,
    lane_profile=None,
    env=None,
    width_nominal=None,
    spawn_shift_m=0.0,
    layout_variant=None,
):
    code = card["id"][:2]
    declared_speeds = settings["human_preferred_speed_mps"]
    human_speed = declared_speeds.get(interaction, declared_speeds["default"])
    if layout_variant is not None:
        human_speed = layout_variant.human_speed_mps
    if not 0.7 <= human_speed <= 1.3:
        raise ValueError("PBL6 preferred human speed must be within 1.0 ± 0.3 m/s")
    width_nominal = width if width_nominal is None else width_nominal
    base = _runtime_config(
        repo,
        card,
        binding,
        interaction,
        width,
        settings["backends"][0],
        human_speed,
        width_nominal=width_nominal,
        layout_variant=layout_variant,
    )
    lane_rule = env_record = None
    if lane_profile is not None:
        # The lane depends on the human disc and maximum speed of the composed scenario.
        human_profile = base.scenarios.human_profile
        radius, max_speed = float(human_profile.radius_m), float(human_profile.max_speed_mps)
        wall_margin = episode_wall_margin(
            lane_profile, max_speed_mps=max_speed, human_radius_m=radius
        )
        lane_from_wall = human_lane_from_wall(
            lane_profile, max_speed_mps=max_speed, human_radius_m=radius
        )
        lane_rule = {
            "profile_id": lane_profile["profile_id"],
            "profile_version": lane_profile["profile_version"],
            "profile_sha256": lane_profile["profile_sha256"],
            "human_radius_m": radius,
            "human_max_speed_mps": max_speed,
            "wall_margin_m": wall_margin,
            "lane_from_wall_m": lane_from_wall,
            "required_min_wall_distance_m": radius + wall_margin,
        }
        roster = _authored_roster(
            code, interaction, width, width_nominal, lane_from_wall, layout_variant, env
        )
        if spawn_shift_m:
            roster = _shift_spawns(roster, spawn_shift_m)
        if env is not None:
            roster, env_record = _head_count_rule(
                code, width, width_nominal, roster, human_speed, env
            )
        if layout_variant is not None and hasattr(layout_variant, "validate_roster"):
            layout_variant.validate_roster(roster, env, settings["spawn_jitter_m"])
        base = _runtime_config(
            repo,
            card,
            binding,
            interaction,
            width,
            settings["backends"][0],
            human_speed,
            lane_from_wall,
            roster,
            layout_variant=layout_variant,
        )
    world = build_world(base)
    actors = (world.scene.robot, *world.scene.humans)
    collision, measured = inspect_actors(world)
    walkable = build_walkable(collision.planar_world())
    polygon = walkable.native_polygon()
    footprints = {
        actor.entity_id: Footprint.from_measurement(
            measured[actor.entity_id], actor.radius_m
        )
        for actor in actors
    }
    margin = settings["planning_margin_m"]
    spaces = {
        actor: centre_space(polygon, footprint.radius_m + margin)
        for actor, footprint in footprints.items()
    }
    doorway_y = layout_variant.doorway_y if layout_variant is not None else 0.0
    routes = _routes(code, interaction, actors, doorway_y)
    paths, jitter = _scene_checks(
        actors, footprints, spaces, polygon, routes, margin, settings["spawn_jitter_m"]
    )
    crossing_x = layout_variant.parameters.get("intersection_center_x_m", 0.0) if layout_variant else 0.0
    sections = _surveys(code, routes, walkable, doorway_y, crossing_x)
    opening = min(section["min_width_m"] for section in sections)
    if not isclose(opening, width, abs_tol=TOLERANCE_M, rel_tol=0):
        raise ValueError(f"{code}/{interaction} aperture {opening} != {width}")
    robot_path = paths[actors[0].entity_id]
    dt = base.simulation.control_dt_ns
    ticks = ceil(
        settings["timeout_factor"]
        * robot_path["static_shortest_path_m"]
        / settings["timeout_reference_speed_mps"]
        * 1e9
        / dt
    )
    with read_write(base):
        base.experiments.duration_ns = ticks * dt
    runtime = OmegaConf.to_container(base, resolve=True, throw_on_missing=True)
    # Lock runtime backend defaults once, independent of batch size or host.
    backend_configs = {}
    control = settings.get("noncooperative")
    for backend in (*settings["backends"], *([control["backend"]] if control else [])):
        backend_config = OmegaConf.to_container(
            OmegaConf.load(repo / "configs/humans" / f"{backend}.yaml"), resolve=True
        )
        speed_key = (
            "speed_mps"
            if backend in ("orca", NONCOOPERATIVE_ENGINE)
            else "desired_speed"
        )
        backend_config[speed_key] = human_speed
        if backend_config["backend"] != backend:
            raise ValueError(f"inconsistent human backend config {backend}")
        backend_configs[backend] = backend_config
    runtime["humans"] = backend_configs[settings["backends"][0]]
    actor_metadata = {}
    for index, actor in enumerate(actors):
        actor_id = actor.entity_id
        foot = footprints[actor_id]
        start = routes[actor_id][0]
        compiled = measured[actor_id]
        if not (
            dist(compiled["compiled_root_xy_m"], start) <= TOLERANCE_M
            and isclose(
                compiled["compiled_root_yaw_rad"], actor.pose.yaw, abs_tol=TOLERANCE_M
            )
            and compiled["initial_velocity_world"] == [0.0, 0.0, 0.0]
        ):
            raise ValueError(f"native reset geometry mismatch for {actor_id}")
        actor_metadata[actor_id] = {
            "entity_id": actor_id,
            "pose_world_m_rad": [*start, actor.pose.yaw],
            "goal_world_m": list(routes[actor_id][-1]),
            "initial_velocity_world_mps_radps": compiled["initial_velocity_world"],
            "footprint": {
                **compiled,
                "runtime_guard_radius_m": actor.radius_m,
                "outer_disc_radius_m": foot.radius_m,
            },
            "preferred_speed_mps": human_speed
            if index
            else settings["timeout_reference_speed_mps"],
            "group_id": "group_01" if code == "MG" and index in (1, 2) else None,
        }
    # Validate the far bound in Hydra's authored frame as well as the surveyed world.
    shifted = OmegaConf.create(runtime)
    jitter_directions = {}
    for raw in shifted.scenarios.humans:
        actor_id = raw.id
        a, b = routes[actor_id][:2]
        norm = dist(a, b)
        dx, dy = ((b[i] - a[i]) / norm for i in range(2))
        jitter_directions[actor_id] = [dx, dy]
        raw.initial_pose[0] += dx * jitter[actor_id]
        raw.initial_pose[1] += dy * jitter[actor_id]
    _, shifted_scene = validate_scene_config(shifted)
    for actor in shifted_scene.humans:
        actor_id = actor.entity_id
        expected = [
            a + b * jitter[actor_id]
            for a, b in zip(
                routes[actor_id][0], jitter_directions[actor_id], strict=True
            )
        ]
        if dist(expected, (actor.pose.x, actor.pose.y)) > TOLERANCE_M:
            raise ValueError("spawn jitter crosses a nonlinear authored resize band")

    geometry_id = walkable.geometry_hash
    layout_id = f"{runtime['worlds']['id']}_{geometry_id[:16]}"
    geometry = {
        "schema_version": 1,
        "frame_id": "world",
        "length_unit": "m",
        "world_id": runtime["worlds"]["id"],
        "layout_id": layout_id,
        "geometry_sha256": geometry_id,
        "static_projection_error_m": walkable.projection_error_m,
        "navigable_area_m2": polygon.area,
        "area_definition": "Compiled planar floor union minus static collision solids (zero-radius map).",
        "robot_reference_centre_area_m2": centre_space(
            polygon, footprints[actors[0].entity_id].radius_m
        ).area,
        "polygon_buffer_guard_m": BUFFER_GUARD_M,
        "free_space_polygon_world_m": {
            "exterior": tuple(polygon.exterior.coords),
            "holes": [tuple(ring.coords) for ring in polygon.interiors],
        },
    }
    feasibility = _interaction_checks(
        code,
        interaction,
        routes,
        paths,
        footprints,
        jitter,
        settings,
        human_speed,
        runtime["experiments"]["duration_ns"] / 1e9,
        polygon,
        (base.robots.max_linear_speed_mps, base.scenarios.human_profile.max_speed_mps),
        crossing_x,
    )
    corridor = {
        "corridor_width_m": width,
        "min_effective_width_m": opening,
        "bottlenecks": sections,
        "planning_margin_per_actor_m": margin,
        "personal_space_m": settings["personal_space_m"],
        "pbl6_pair_screen": {
            "reference_widths_m": settings["pbl6_reference_actor_widths_m"],
            "reference_profile_slack_m": opening
            - sum(settings["pbl6_reference_actor_widths_m"])
            - 2 * margin,
            "runtime_disc_profile_slack_m": opening
            - 2 * (sum(actor.radius_m for actor in actors[:2]) + margin),
            "formula": "width - robot_width - human_width - 2 * d_safe",
        },
        "transverse_slack_m": {
            "body_y_at_zero_yaw": opening
            - sum(measured[actor.entity_id]["body_y_width_m"] for actor in actors[:2]),
            "rotation_independent_planning_slack": opening
            - 2
            * sum(
                footprints[actor.entity_id].radius_m + margin for actor in actors[:2]
            ),
        },
    }
    case = {
        "case_id": f"{code.lower()}_{interaction}_w{round(width_nominal * 100):03d}",
        "scenario_card_id": code,
        "benchmark_card_id": card["id"],
        "benchmark_binding_ref": binding_id,
        "benchmark_binding_approval": binding["approval"],
        "interaction": interaction,
        "world_id": geometry["world_id"],
        "layout_id": layout_id,
        "geometry_sha256": geometry_id,
        "corridor_geometry": corridor,
        "shortest_feasible_path_m": robot_path["static_shortest_path_m"],
        "timeout_s": runtime["experiments"]["duration_ns"] / 1e9,
        "people_count": len(actors) - 1,
        "actors": actor_metadata,
        "actor_route_checks": paths,
        "feasibility": feasibility,
        "spawn_jitter_m": jitter,
        "spawn_jitter_direction": jitter_directions,
        "base_runtime_config": runtime,
        "backend_configs": backend_configs,
        "mjcf_sources_sha256": dict(world.source_sha256),
        "prototype_model_sha256": hashlib.sha256(world.mjcf.encode()).hexdigest(),
    }
    if layout_variant is not None:
        case["case_id"] = layout_variant.case_id
        case["layout_parameters"] = layout_variant.parameters
        if code == "ND" and layout_variant.parameters["departure_delay_s"]:
            for actor_id in actor_metadata.keys() - {"robot"}:
                actor_metadata[actor_id]["route_legs"] = [{
                    "target_xy_m": list(routes[actor_id][-1]),
                    "depart_s": layout_variant.parameters["departure_delay_s"],
                }]
    if lane_rule is not None:
        lane_rule["min_human_endpoint_wall_distance_m"] = check_human_endpoints(
            polygon,
            case_human_endpoints(case),
            lane_rule["required_min_wall_distance_m"],
            label=case["case_id"],
        )
        case["human_lane_rule"] = lane_rule
    if env_record is not None:
        env_record["spawn_shift_m"] = spawn_shift_m
        case["env_rules"] = env_record
        case["width_nominal_m"] = width_nominal
        case["width_actual_m"] = width
    return case, geometry


def _actor_override(actor):
    fields = ",".join(
        f"{key}:{json.dumps(value) if not isinstance(value, str) else value}"
        for key, value in actor.items()
    )
    return "{" + fields + "}"


def _compile_open_space_case(repo, settings, env, lane_profile, candidate):
    """D-ENV E4: compile one OS candidate (room, pillars, robot, humans with route legs)."""
    width, length = candidate.room_m
    floorplan = candidate.params.get("floorplan")
    width_nominal = candidate.params.get("room_nominal_m", candidate.room_m)[0]
    if floorplan:
        width = floorplan["bottleneck_width_m"]
        width_nominal = floorplan["width_nominal_m"]
    humans = candidate.humans
    mean_speed = (
        sum(h["speed_mps"] for h in humans) / len(humans)
        if humans else settings["human_preferred_speed_mps"]["default"]
    )
    robot = {
        "id": "robot",
        "initial_pose": list(candidate.robot_start),
        "goal": list(candidate.robot_goal),
    }
    people = [
        {"id": h["id"], "initial_pose": [*h["start"], h["yaw"]], "goal": list(h["legs"][-1]["target_xy_m"])}
        for h in humans
    ]
    static_overrides = []
    if candidate.pillar_radius_m is not None:
        static_overrides.append(f"worlds.pillar_radius_m={candidate.pillar_radius_m}")
    if candidate.boxes_xywh_m:
        static_overrides.append(f"+worlds.boxes_xywh_m={json.dumps(candidate.boxes_xywh_m)}")
    if candidate.static_human_proxy_yaws_rad:
        static_overrides.append(
            f"+worlds.static_human_proxy_yaws_rad={json.dumps(candidate.static_human_proxy_yaws_rad)}"
        )
    world_id = floorplan["world_id"] if floorplan else "open_space"
    world_mount = (
        tuple(floorplan["world_overrides"]) if floorplan else (
            f"worlds.length_m={length}",
            f"worlds.width_m={width}",
            f"worlds.pillars_xy_m={json.dumps([list(p) for p in candidate.pillars_xy_m])}",
            *static_overrides,
        )
    )
    floorplan_e1 = None
    if floorplan:
        evaluated, floorplan_e1 = _head_count_rule("FP", width, width_nominal, (robot, people), mean_speed, env)
        if evaluated[1] != people:
            raise ExcludedCase("floorplan_roster_exceeds_bottleneck_e1", floorplan_e1)
    base = compose_config(
        repo / "configs",
        overrides=(
            f"worlds={world_id}",
            *world_mount,
            "scenarios=open_space",
            f"humans={settings['backends'][0]}",
            "robots=mecanum_robot",
            "simulation.observation_sensors=[]",
            "simulation.human_visuals=proxy",
            f"scenarios.robot={_actor_override(robot)}",
            f"scenarios.humans=[{','.join(_actor_override(person) for person in people)}]",
            f"humans.speed_mps={mean_speed}",
        ),
    )
    human_profile = base.scenarios.human_profile
    radius, max_speed = float(human_profile.radius_m), float(human_profile.max_speed_mps)
    wall_margin = episode_wall_margin(lane_profile, max_speed_mps=max_speed, human_radius_m=radius)
    lane_from_wall = human_lane_from_wall(lane_profile, max_speed_mps=max_speed, human_radius_m=radius)
    world = build_world(base)
    actors = (world.scene.robot, *world.scene.humans)
    collision, measured = inspect_actors(world)
    walkable = build_walkable(collision.planar_world())
    polygon = walkable.native_polygon()
    footprints = {
        actor.entity_id: Footprint.from_measurement(measured[actor.entity_id], actor.radius_m)
        for actor in actors
    }
    margin = settings["planning_margin_m"]
    spaces = {
        actor: centre_space(polygon, footprint.radius_m + margin)
        for actor, footprint in footprints.items()
    }
    routes = {"robot": [tuple(robot["initial_pose"][:2]), tuple(robot["goal"])]}
    for human in humans:
        routes[human["id"]] = [tuple(human["start"]), *(tuple(leg["target_xy_m"]) for leg in human["legs"])]
    paths, jitter = _scene_checks(
        actors, footprints, spaces, polygon, routes, margin, settings["spawn_jitter_m"]
    )
    robot_path = paths["robot"]
    if floorplan:
        length_m = robot_path["static_shortest_path_m"]
        if not 6.0 <= length_m <= 16.0:
            raise ExcludedCase("floorplan_reference_length", {"length_m": length_m})
        from shapely.geometry import LineString

        reference = LineString(robot_path["static_shortest_path_xy_m"])
        crossing = [name for name, route in routes.items() if name != "robot" and LineString(route).crosses(reference)]
        if not crossing:
            raise ExcludedCase("floorplan_missing_crossing", {})
    dt = base.simulation.control_dt_ns
    ticks = ceil(
        settings["timeout_factor"] * robot_path["static_shortest_path_m"]
        / settings["timeout_reference_speed_mps"] * 1e9 / dt
    )
    with read_write(base):
        base.experiments.duration_ns = ticks * dt
    runtime = OmegaConf.to_container(base, resolve=True, throw_on_missing=True)
    backend_configs = {}
    control = settings.get("noncooperative")
    for backend in (*settings["backends"], *([control["backend"]] if control else [])):
        backend_config = OmegaConf.to_container(
            OmegaConf.load(repo / "configs/humans" / f"{backend}.yaml"), resolve=True
        )
        speed_key = "speed_mps" if backend in ("orca", NONCOOPERATIVE_ENGINE) else "desired_speed"
        backend_config[speed_key] = mean_speed
        backend_configs[backend] = backend_config
    runtime["humans"] = backend_configs[settings["backends"][0]]
    by_id = {h["id"]: h for h in humans}
    actor_metadata = {}
    for actor in actors:
        actor_id = actor.entity_id
        compiled = measured[actor_id]
        entry = {
            "entity_id": actor_id,
            "pose_world_m_rad": [*routes[actor_id][0], actor.pose.yaw],
            "goal_world_m": list(routes[actor_id][-1]),
            "initial_velocity_world_mps_radps": compiled["initial_velocity_world"],
            "footprint": {
                **compiled,
                "runtime_guard_radius_m": actor.radius_m,
                "outer_disc_radius_m": footprints[actor_id].radius_m,
            },
            "preferred_speed_mps": by_id[actor_id]["speed_mps"]
            if actor_id in by_id
            else settings["timeout_reference_speed_mps"],
            "group_id": by_id[actor_id]["group_id"] if actor_id in by_id else None,
        }
        if actor_id in by_id:
            entry["route_legs"] = [
                {"target_xy_m": list(leg["target_xy_m"]), "depart_s": leg["depart_s"]}
                for leg in by_id[actor_id]["legs"]
            ]
        actor_metadata[actor_id] = entry
    jitter_directions = {}
    for human in humans:
        a, b = routes[human["id"]][:2]
        norm = dist(a, b)
        jitter_directions[human["id"]] = [(b[0] - a[0]) / norm, (b[1] - a[1]) / norm]
    geometry_id = walkable.geometry_hash
    layout_id = f"{'floorplan' if floorplan else 'open_space'}_{geometry_id[:16]}"
    geometry = {
        "schema_version": 1,
        "frame_id": "world",
        "length_unit": "m",
        "world_id": world_id,
        "layout_id": layout_id,
        "geometry_sha256": geometry_id,
        "static_projection_error_m": walkable.projection_error_m,
        "navigable_area_m2": polygon.area,
        "area_definition": "Compiled planar floor union minus static collision solids (zero-radius map).",
        "robot_reference_centre_area_m2": centre_space(polygon, footprints["robot"].radius_m).area,
        "polygon_buffer_guard_m": BUFFER_GUARD_M,
        "free_space_polygon_world_m": {
            "exterior": tuple(polygon.exterior.coords),
            "holes": [tuple(ring.coords) for ring in polygon.interiors],
        },
    }
    ids = [h["id"] for h in humans]
    case = {
        "case_id": candidate.case_id,
        "scenario_card_id": "OS",
        "benchmark_card_id": "OS_Open_Space",
        "benchmark_binding_ref": None,
        "benchmark_binding_approval": "docs/research/RESEARCHER_DECISION_REGISTER.md (D-ENV E4, 2026-12-06)",
        "interaction": candidate.pattern.lower(),
        "os_pattern": candidate.pattern,
        "os_room_id": candidate.params["room_id"],
        "os_trial": candidate.trial,
        "os_parameters": candidate.params,
        "world_id": world_id,
        "layout_id": layout_id,
        "geometry_sha256": geometry_id,
        "corridor_geometry": {
            "corridor_width_m": width,
            "room_length_m": length,
            "pillars_xy_m": [list(p) for p in candidate.pillars_xy_m],
            "pillar_diameter_m": settings["d_env"]["open_space"]["pillar_diameter_m"],
            "planning_margin_per_actor_m": margin,
        },
        "width_nominal_m": width_nominal,
        "width_actual_m": width,
        "shortest_feasible_path_m": robot_path["static_shortest_path_m"],
        "timeout_s": runtime["experiments"]["duration_ns"] / 1e9,
        "people_count": len(humans),
        "actors": actor_metadata,
        "actor_route_checks": paths,
        "spawn_jitter_m": jitter,
        "spawn_jitter_direction": jitter_directions,
        "base_runtime_config": runtime,
        "backend_configs": backend_configs,
        "mjcf_sources_sha256": dict(world.source_sha256),
        "prototype_model_sha256": hashlib.sha256(world.mjcf.encode()).hexdigest(),
        "env_rules": {
            "decision": "D-ENV 2026-12-06",
            "width_nominal_m": width_nominal,
            "width_actual_m": width,
            "width_delta_m": 0.0,
            "d_robot_m": env.d_robot_m,
            "planning_margin_m": env.planning_margin_m,
            "character_by_human": {h: env.character(k) for k, h in enumerate(ids)},
            "hw_by_human_m": env.hw_by_human(ids),
            "shared_cross_section_humans": [],
            "w_multi_min_m": None,
            "multi_human_allowed": True,
            "roster_rule": "open_space",
            "humans_removed": [],
            "spawn_shift_m": 0.0,
        },
    }
    if floorplan:
        for key in ("os_pattern", "os_room_id", "os_trial", "os_parameters"):
            case.pop(key)
        case.update(
            scenario_card_id="FP",
            benchmark_card_id="FP_Floorplan",
            benchmark_binding_approval="docs/research/RESEARCHER_DECISION_REGISTER.md (D-WORLD-2 3e)",
            interaction=floorplan["recipe"],
            floorplan={**floorplan, "crossing_humans": crossing},
            env_rules={**floorplan_e1, "spawn_shift_m": 0.0},
        )
    lane_rule = {
        "profile_id": lane_profile["profile_id"],
        "profile_version": lane_profile["profile_version"],
        "profile_sha256": lane_profile["profile_sha256"],
        "human_radius_m": radius,
        "human_max_speed_mps": max_speed,
        "wall_margin_m": wall_margin,
        "lane_from_wall_m": lane_from_wall,
        "required_min_wall_distance_m": radius + wall_margin,
    }
    waypoints = [
        (h["id"], "waypoint", *leg["target_xy_m"]) for h in humans for leg in h["legs"][:-1]
    ]
    lane_rule["min_human_endpoint_wall_distance_m"] = check_human_endpoints(
        polygon,
        [*case_human_endpoints(case), *waypoints],
        lane_rule["required_min_wall_distance_m"],
        label=case["case_id"],
    ) if humans else None
    case["human_lane_rule"] = lane_rule
    if candidate.boxes_xywh_m:
        case["corridor_geometry"]["boxes_xywh_m"] = [list(b) for b in candidate.boxes_xywh_m]
    if candidate.pillar_radius_m is not None:
        case["corridor_geometry"]["pillar_diameter_m"] = 2 * candidate.pillar_radius_m
    if world.scene.human_props:
        case["static_human_proxy"] = True
        case["static_human_proxies"] = [
            {
                "entity_id": prop.entity_id,
                "pose_world_m_rad": [prop.pose.x, prop.pose.y, prop.pose.yaw],
                "radius_m": candidate.pillar_radius_m,
                "clip": "idle",
            }
            for prop in world.scene.human_props
        ]
    nominal = _solve(case, polygon, env, "nominal")
    if nominal["status"] != "WITNESS":
        raise ExcludedCase(
            "witness_timeout" if nominal.get("reason") == "witness_timeout" else "no_witness",
            {"nominal": nominal},
        )
    _attach_noncooperative_paths(case, polygon)
    control_result = _solve(case, polygon, env, "noncooperative")
    case["solvability"] = {
        "decision": "D-ENV E2 2026-12-06",
        "status": "WITNESS",
        "method": "space_time_lattice_search_v1 (0.05 m x 0.1 s, initial heading, exact re-check)",
        "nominal": nominal,
        "noncooperative": control_result,
        "noncooperative_wall_blocked_humans": noncooperative_wall_blocked(case, polygon),
        "noncooperative_allowed": control_result["status"] == "WITNESS"
        and not noncooperative_wall_blocked(case, polygon),
        "attempts": [{"width_delta_m": 0.0, "spawn_shift_m": 0.0, "people_count": len(humans),
                      "status": "WITNESS", "reason": None}],
    }
    kind = nominal["witness"]["type"]
    case["feasibility"] = {
        "classification": "SPATIALLY_FEASIBLE" if kind == "spatial" else "TEMPORALLY_FEASIBLE",
        "source": "D-ENV E2 witness",
        "witness": None,
    }
    return case, geometry


def _compile_open_space(repo, settings, env, lane_profile):
    """E4 card OS: per pattern x room, the first ``cases_per_cell`` solvable candidates in trial
    (hash) order. No selection on MPPI results (researcher 2026-12-07 PM: the E5 screening is
    dropped; ``mppi_hard`` is a post-collection label)."""
    from .open_space import Rejected, generate

    rules = settings["d_env"]["open_space"]
    per_cell = int(rules["cases_per_cell"])
    hw = [env.hw_by_human([f"human_{k + 1:02d}" for k in range(8)])[f"human_{k + 1:02d}"] for k in range(8)]
    profile = OmegaConf.load(repo / "configs/scenarios/open_space.yaml").human_profile
    max_speed, radius = float(profile.max_speed_mps), float(profile.radius_m)
    lane = human_lane_from_wall(lane_profile, max_speed_mps=max_speed, human_radius_m=radius)
    cases, layouts, rejected = [], {}, []
    for pattern in rules["patterns"]:
        budget = int(rules["max_trials_per_pattern"])
        for room in rules["rooms_m"]:
            accepted = 0
            for trial in range(budget):
                if accepted >= per_cell:
                    break
                try:
                    candidate = generate(
                        pattern, room, trial, rules, hw,
                        lane_from_wall_m=lane, robot_radius_m=env.limits.radius_m,
                        margin_m=env.planning_margin_m, max_human_speed_mps=max_speed,
                        spawn_jitter_m=float(settings["spawn_jitter_m"]),
                    )
                    case, geometry = _compile_open_space_case(repo, settings, env, lane_profile, candidate)
                except (Rejected, ExcludedCase, ValueError, ConfigurationError) as exc:
                    rejected.append({"pattern": pattern, "room_m": list(room), "trial": trial,
                                     "reason": getattr(exc, "reason", None) or str(exc)[:160]})
                    continue
                case["selection"] = {
                    "rule": "first solvable candidates in hash order (E4); not selected on MPPI results",
                    "mppi_screened": False,
                }
                cases.append(case)
                layouts[geometry["layout_id"]] = geometry
                accepted += 1
    return cases, layouts, rejected


def _compile_solvable_case(
    repo, settings, card, binding_id, binding, interaction, width, lane_profile, env,
    layout_variant=None,
):
    """D-ENV E2.3: compile, search a witness, repair in order, or exclude (no_witness).

    (a) spawn shifts along the human routes, at most 3; (b) widen the corridor by the
    configured deltas (each again with the shifts); (c) ``no_witness``. The width stays the
    case's nominal width for its ID and strata; ``width_actual_m`` records the widening."""
    rules = settings["d_env"]
    shifts = [0.0, *rules["spawn_shift_repairs_m"]]
    deltas = [0.0, *rules["width_deltas_m"]]
    if layout_variant is not None and layout_variant.card == "ND":
        deltas = [0.0]  # D-LAYOUT B-ND preserves the measured aperture too.
    forced = rules.get("width_delta_overrides_m", {}).get(
        f"{card['id'][:2].lower()}_{interaction}_w{round(width * 100):03d}"
    )
    if forced is not None:
        deltas = [d for d in deltas if d >= forced - 1e-12]
    attempts = []
    for delta in deltas:
        for shift in shifts:
            try:
                case, geometry = _compile_case(
                    repo,
                    settings,
                    card,
                    binding_id,
                    binding,
                    interaction,
                    round(width + delta, 9),
                    lane_profile,
                    env,
                    width,
                    shift,
                    layout_variant,
                )
            except ExcludedCase:
                raise
            except ValueError as exc:
                attempts.append({"width_delta_m": delta, "spawn_shift_m": shift, "status": "INVALID", "reason": str(exc)[:200]})
                continue
            polygon = Polygon(
                geometry["free_space_polygon_world_m"]["exterior"],
                geometry["free_space_polygon_world_m"]["holes"],
            )
            nominal = _solve(case, polygon, env, "nominal")
            if (layout_variant is not None and layout_variant.card == "ND"
                    and nominal["status"] == "WITNESS" and nominal["witness"]["type"] != "temporal"):
                nominal = {"status": "UNKNOWN", "reason": "nd_requires_temporal_witness"}
            attempts.append(
                {
                    "width_delta_m": delta,
                    "spawn_shift_m": shift,
                    "people_count": case["people_count"],
                    "status": nominal["status"],
                    "reason": nominal.get("reason"),
                }
            )
            if nominal["status"] != "WITNESS":
                continue
            _attach_noncooperative_paths(case, polygon)
            control = _solve(case, polygon, env, "noncooperative")
            case["solvability"] = {
                "decision": "D-ENV E2 2026-12-06",
                "status": "WITNESS",
                "method": "space_time_lattice_search_v1 (0.05 m x 0.1 s, initial heading, exact re-check)",
                "nominal": nominal,
                "noncooperative": control,
                "noncooperative_wall_blocked_humans": noncooperative_wall_blocked(case, polygon),
                "noncooperative_allowed": control["status"] == "WITNESS"
                and not noncooperative_wall_blocked(case, polygon),
                "attempts": attempts,
            }
            return case, geometry
    timed_out = any(a.get("reason") == "witness_timeout" for a in attempts)
    raise ExcludedCase("witness_timeout" if timed_out else "no_witness", {"attempts": attempts})


def _attach_noncooperative_paths(case, polygon):
    """NC reference paths (A2, 2026-12-07): stored per human in the case, and the bent ones in
    the scripted_noncoop backend config the runtime reads."""
    from .nc_paths import noncooperative_reference_path

    nc = case["backend_configs"].get(NONCOOPERATIVE_ENGINE)
    if nc is None:
        return
    lane = float(case["human_lane_rule"]["lane_from_wall_m"])
    dt_s = int(case["base_runtime_config"]["simulation"]["human_control_dt_ns"]) / 1e9
    paths = {}
    for human in sorted(case["actors"]):
        if human == "robot":
            continue
        route = case["actor_route_checks"][human]["interaction_route_xy_m"]
        paths[human] = noncooperative_reference_path(
            polygon, route[0], route[-1], lane_m=lane, speed_mps=float(nc["speed_mps"]), dt_s=dt_s
        )
    case["noncooperative_reference_paths"] = paths
    bent = {h: p["path_xy_m"] for h, p in paths.items() if not p["straight"] and p["path_xy_m"]}
    nc.pop("reference_paths_xy_m", None)
    if bent:
        nc["reference_paths_xy_m"] = bent


def _solve(case, polygon, env, mode):
    problem, robot_path = case_problem(case, polygon, env, mode=mode)
    return solve_case(problem, robot_path)


def compile_catalog(repo: Path, profile: Path):
    """Freeze all geometry and runtime bases once. Planning thereafter is pure Python."""
    settings = OmegaConf.to_container(
        OmegaConf.load(profile), resolve=True, throw_on_missing=True
    )
    bindings_file = repo / "configs/benchmarks/bindings.yaml"
    bindings = OmegaConf.to_container(OmegaConf.load(bindings_file), resolve=True)
    historical = compile_plan(repo, 2, bindings)
    if (
        settings["schema_version"] != 1
        or tuple(settings["widths_m"]) != PBL6_WIDTHS_M
        or set(settings["cards"]) != set(CARD_IDS)
        or set(settings["backends"]) != set(historical["matrix"]["backends"])
    ):
        raise ValueError(
            "P1 catalog must preserve the research Card, width and engine rosters"
        )
    control = settings.get("noncooperative")
    if control is not None and (
        control.get("backend") != NONCOOPERATIVE_ENGINE
        or control.get("candidate_class") != NONCOOPERATIVE_CLASS
        or not isinstance(control.get("assignment_slots"), int)
        or control["assignment_slots"] < 1
    ):
        raise ValueError(
            "noncooperative control needs backend scripted_noncoop, class NC "
            "and a positive assignment_slots"
        )
    for field in ("planning_margin_m", "spawn_jitter_m"):
        if finite(settings[field], field) < 0:
            raise ValueError(f"{field} must be non-negative")
    positive(settings["timeout_reference_speed_mps"], "timeout reference speed")
    if settings["timeout_factor"] not in (1.5, 2.0):
        raise ValueError("timeout factor must be 1.5 or 2.0 for PBL6")
    if settings["personal_space_m"] is not None:
        positive(settings["personal_space_m"], "personal space")
    lane_profile = env = None
    if settings.get("human_articulation_profile"):
        lane_profile = load_profile(repo / settings["human_articulation_profile"], repo_root=repo)
        if settings.get("d_env") is not None:
            env = load_env_quantities(repo, settings, lane_profile)
    cases, layouts, excluded = [], {}, []
    inventory = defaultdict(list)
    for offset, card_id in enumerate(CARD_IDS):
        item = settings["cards"][card_id]
        widths = PBL6_WIDTHS_M[offset:] + PBL6_WIDTHS_M[:offset]
        for interaction in item["interactions"]:
            inventory[card_id].extend((interaction, width) for width in widths)
        if card_id.startswith("ND"):
            inventory[card_id].append(
                ("doorway_centerline_counterexample", PBL6_WIDTHS_M[0])
            )
    # Round-robin Cards at each level. Secondary OT subtypes and the restricted ND
    # case are inserted in the second round of card-specific reference conditions.
    alternatives = {
        "ND_Doorway_Passing": ("doorway_centerline_counterexample", 0.9),
        "OT_Same_Direction": ("following", 2.1),
    }
    for card_id, item in alternatives.items():
        inventory[card_id].remove(item)
        inventory[card_id].insert(1, item)
    for level in range(max(map(len, inventory.values()))):
        for card_id in CARD_IDS:
            if level >= len(inventory[card_id]):
                continue
            interaction, width = inventory[card_id][level]
            entry = settings["cards"][card_id]
            binding_id = entry.get("subtype_bindings", {}).get(
                interaction, entry["binding"]
            )
            binding = bindings["conditions"][binding_id]
            try:
                if env is None:
                    case, geometry = _compile_case(
                        repo,
                        settings,
                        historical["cards"][card_id],
                        binding_id,
                        binding,
                        interaction,
                        width,
                        lane_profile,
                    )
                else:
                    case, geometry = _compile_solvable_case(
                        repo,
                        settings,
                        historical["cards"][card_id],
                        binding_id,
                        binding,
                        interaction,
                        width,
                        lane_profile,
                        env,
                    )
            except ExcludedCase as exclusion:
                excluded.append(
                    {
                        "case_id": f"{card_id[:2].lower()}_{interaction}_w{round(width * 100):03d}",
                        "scenario_card_id": card_id[:2],
                        "interaction": interaction,
                        "width_nominal_m": width,
                        "reason": exclusion.reason,
                        "details": exclusion.details,
                    }
                )
                continue
            cases.append(case)
            layouts[geometry["layout_id"]] = geometry

    open_space_rejections = []
    if env is not None and settings["d_env"].get("open_space"):
        os_cases, os_layouts, open_space_rejections = _compile_open_space(
            repo, settings, env, lane_profile
        )
        cases.extend(os_cases)
        layouts.update(os_layouts)

    qualification_records = None
    excluded_pairs = []
    if env is not None:
        from .qualification_records import (
            apply_records,
            load_guard_record,
            load_replay_record,
        )

        d_env = settings["d_env"]
        guard = load_guard_record(repo, d_env["guard_record"]) if d_env.get("guard_record") else None
        replay = (
            load_replay_record(repo, d_env["witness_replay_record"])
            if d_env.get("witness_replay_record")
            else None
        )
        cases, replay_excluded, excluded_pairs = apply_records(
            cases, guard=guard, replay=replay, nc_backend=NONCOOPERATIVE_ENGINE
        )
        excluded.extend(replay_excluded)
        used = {case["layout_id"] for case in cases}
        layouts = {k: v for k, v in layouts.items() if k in used}
    complexity = None
    if env is not None and settings["d_env"].get("complexity"):
        # Pre-collection complexity tag (2026-12-07 PM): computed on the final case set, a
        # report / stratification tag only (never selects or excludes).
        from .complexity import assign, case_factors
        from .human_lanes import free_space_polygon

        factors = {
            case["case_id"]: case_factors(
                case, free_space_polygon(layouts[case["layout_id"]]["free_space_polygon_world_m"]), env, settings
            )
            for case in cases
        }
        complexity = assign(cases, factors, settings["d_env"]["complexity"])
        qualification_records = {
            name: None if rec is None else {"path": rec["path"], "sha256": rec["sha256"]}
            for name, rec in (("guard_record", guard), ("witness_replay_record", replay))
        }

    def git(*args):
        return subprocess.check_output(
            ("git", "-C", str(repo), *args), text=True
        ).strip()

    proof_sources = (
        "src/narrow_nav/dataset/scenarios.py",
        "src/narrow_nav/dataset/geometry.py",
        "src/narrow_nav/dataset/master_plan.py",
        "src/narrow_nav/dataset/human_lanes.py",
        "src/narrow_nav/dataset/human_articulation_profile.py",
        "src/narrow_nav/dataset/env_rules.py",
        "src/narrow_nav/dataset/solvability.py",
        "src/narrow_nav/dataset/open_space.py",
        "src/narrow_nav/dataset/nc_paths.py",
        "src/narrow_nav/dataset/qualification_records.py",
        "src/narrow_nav/dataset/complexity.py",
        "src/narrow_nav/simulation/mujoco/geometry.py",
        "src/narrow_nav/simulation/geometry_inspector.py",
        "src/narrow_nav/simulation/world_builder.py",
        "src/narrow_nav/simulation/configuration.py",
        "src/narrow_nav/core/seed.py",
    )
    catalog = {
        "schema_version": 1,
        "generator_version": GENERATOR_VERSION,
        "profile": settings,
        "provenance": {
            "git_commit": git("rev-parse", "HEAD"),
            "git_dirty": bool(git("status", "--porcelain")),
            "research_docx_sha256": _source_hash(
                repo / "docs/research/PBL6_DATASET_SPECIFICATION.docx"
            ),
            "profile_sha256": _source_hash(profile),
            **(
                {
                    "human_articulation_profile": {
                        "profile_id": lane_profile["profile_id"],
                        "profile_version": lane_profile["profile_version"],
                        "profile_sha256": lane_profile["profile_sha256"],
                    }
                }
                if lane_profile is not None
                else {}
            ),
            "benchmark_bindings_sha256": _source_hash(bindings_file),
            "benchmark_plan_manifest_sha256": historical["manifest_sha256"],
            "source_sha256": {
                name: _source_hash(repo / name) for name in proof_sources
            },
            "validation_packages": {
                name: version(name)
                for name in ("mujoco", "mujoco-core", "jupedsim", "pyrvo2", "shapely")
            },
        },
        "cases": cases,
        **(
            {
                "env_quantities": env.record(),
                "qualification_records": qualification_records,
                "complexity": complexity,
                "excluded_cases": excluded,
                "excluded_pairs": excluded_pairs,
                "open_space_rejected_trials": open_space_rejections,
            }
            if env is not None
            else {}
        ),
        "geometry_by_layout_id": layouts,
        "qualification": "PROVISIONAL_LOCAL",
    }
    catalog["catalog_sha256"] = fingerprint(catalog)
    return catalog


def prepare_episode(record, catalog, *, repo=None):
    """Rebuild one locked P1 record for QA/runtime without exposing its oracle to the policy."""
    if record["catalog_sha256"] != catalog["catalog_sha256"]:
        raise ValueError("episode references a different catalog")
    runtime = record["resolved_runtime_config"]
    if (
        fingerprint(runtime) != record["config_sha256"]
        or runtime["seed"] != record["episode_seed"]
    ):
        raise ValueError("episode config fingerprint or seed mismatch")
    case = next(
        case for case in catalog["cases"] if case["case_id"] == record["case_id"]
    )
    config = OmegaConf.create(runtime)
    world = (
        build_world(config)
        if repo is None
        else build_world(config, mjcf_root=repo / "sim/mujoco")
    )
    sources = dict(world.source_sha256)
    expected = case["mjcf_sources_sha256"]
    # p1-v7 (INTEGRATE 2026-12-08): the collection runtime renders Quaternius humans with
    # articulated colliders, which adds the character files and clip digests to the sources of
    # the qualified (proxy) compile. They must equal the digests pinned by the catalog release.
    human_assets = {k: v for k, v in sources.items() if k.startswith("assets/humans/") and k not in expected}
    if human_assets:
        pinned = (
            catalog.get("dataset_v1_release", {})
            .get("collection_runtime", {})
            .get("human_asset_sources_sha256", {})
        )
        if any(pinned.get(k) != v for k, v in human_assets.items()):
            raise ValueError("episode human assets differ from the catalog's pinned collection runtime")
        sources = {k: v for k, v in sources.items() if k not in human_assets}
    if sources != expected:
        raise ValueError("episode MJCF assets differ from qualified catalog")
    walkable = build_walkable(inspect_world(world).planar_world())
    if walkable.geometry_hash != case["geometry_sha256"]:
        raise ValueError("compiled episode world differs from qualified layout")
    expected = {
        actor["entity_id"]: actor
        for actor in (record["robot_init_state"], *record["human_init_state"]["actors"])
    }
    actors = (world.scene.robot, *world.scene.humans)
    if set(expected) != {actor.entity_id for actor in actors}:
        raise ValueError("episode actor roster differs from locked P1")
    for actor in actors:
        expected_actor = expected[actor.entity_id]
        if (
            dist(
                (actor.pose.x, actor.pose.y, actor.pose.yaw),
                expected_actor["pose_world_m_rad"],
            )
            > TOLERANCE_M
            or dist((actor.goal.x, actor.goal.y), expected_actor["goal_world_m"])
            > TOLERANCE_M
        ):
            raise ValueError(
                f"world resize changed locked pose/goal for {actor.entity_id}"
            )
    rule = case.get("human_lane_rule")
    if rule is not None:
        # D13-PROD: the episode's actual (jittered) human spawns and goals.
        check_human_endpoints(
            walkable.native_polygon(),
            [
                (h.entity_id, kind, x, y)
                for h in world.scene.humans
                for kind, x, y in (("spawn", h.pose.x, h.pose.y), ("goal", h.goal.x, h.goal.y))
            ],
            float(rule["required_min_wall_distance_m"]),
            label=record["case_id"],
        )
    OmegaConf.set_readonly(config, True)
    return config
