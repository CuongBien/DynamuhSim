"""OS semantic regions in world metres, with conditional hash sampling."""

from __future__ import annotations

from dataclasses import replace
from math import atan2, ceil, cos, dist, pi, sin, sqrt

from shapely import union_all
from shapely.geometry import LineString, Point, box

from .open_space import PATTERNS, Candidate, Rejected, _Draw, generate
from .world_diversity import _actor, _human, _walkers_min_distance, open_space_world


def semantic_regions(room):
    """Region names and their closed, overlapping XY boxes."""
    width, length = room
    hx, hy = length / 2, width / 2
    return {
        "entrance_west": (-hx, -hy, -0.55 * hx, hy),
        "entrance_east": (0.55 * hx, -hy, hx, hy),
        "waiting_south": (-hx, -hy, hx, -0.52 * hy),
        "waiting_north": (-hx, 0.52 * hy, hx, hy),
        "crossing": (-0.63 * hx, -0.65 * hy, 0.63 * hx, 0.65 * hy),
    }


def region_membership(regions, point):
    x, y = point[:2]
    return [name for name, (xl, yl, xh, yh) in regions.items() if xl <= x <= xh and yl <= y <= yh]


def zone_draw(draw, label, region, inner):
    xl, yl, xh, yh = region
    u, v, w, z = inner
    if max(xl, u) >= min(xh, w) or max(yl, v) >= min(yh, z):
        raise Rejected("empty_semantic_region")
    return (
        draw.uniform(f"{label}_x_m", max(xl, u), min(xh, w)),
        draw.uniform(f"{label}_y_m", max(yl, v), min(yh, z)),
    )


def _locations(candidate):
    yield "robot", [candidate.robot_start[:2], candidate.robot_goal]
    for h in candidate.humans:
        yield h["id"], [h["start"], *(leg["target_xy_m"] for leg in h["legs"])]
    if candidate.static_human_proxy_yaws_rad:
        for i, xy in enumerate(candidate.pillars_xy_m):
            yield f"stationary_{i + 1:02d}", [xy]


def _tag(candidate):
    zones = semantic_regions(candidate.room_m)
    labels = {
        name: [region_membership(zones, point) for point in points]
        for name, points in _locations(candidate)
    }
    if not all(regions for locations in labels.values() for regions in locations):
        raise Rejected("outside_semantic_regions")
    if candidate.pattern == "OS_CONVERGE" and not any(
        "crossing" in batch[1] for actor, batch in labels.items() if actor != "robot" and len(batch) > 2
    ):
        raise Rejected("rendezvous_outside_crossing_region")
    return replace(candidate, params={
        **candidate.params, "semantic_regions_world_bounds_m": zones,
        "semantic_regions_by_actor": labels,
    })


def historic_semantic_annotations(case):
    room = (case["width_actual_m"], case["corridor_geometry"]["room_length_m"])
    zones = semantic_regions(room)
    per_actor = {}
    for name, a in case["actors"].items():
        waypoints = [leg["target_xy_m"] for leg in a.get("route_legs", [])[:-1]]
        per_actor[name] = [region_membership(zones, p) for p in (a["pose_world_m_rad"], *waypoints, a["goal_world_m"])]
    for actor in case.get("static_human_proxies", []):
        per_actor[actor["entity_id"]] = [region_membership(zones, actor["pose_world_m_rad"])]
    return {
        "schema_version": 1,
        "frame_id": "world",
        "length_unit": "m",
        "regions_world_bounds_m": zones,
        "regions_by_actor": per_actor,
        "authored_from_regions": "semantic_regions_world_bounds_m" in case["os_parameters"],
    }


def semantic_variant(pattern, room, trial, settings, rules, env, *, lane, max_speed):
    namespace = "p1/v3/semantic"
    if pattern in PATTERNS:
        ids = [f"human_{i + 1:02d}" for i in range(8)]
        os_rules = settings["d_env"]["open_space"]
        if pattern in ("OS_DISPERSE", "OS_CONVERGE", "OS_SPLIT"):
            # Reserve both walkers' possible spawn offsets in addition to the
            # D-WORLD gap. The inherited case generator keeps its original rules.
            os_rules = {
                **os_rules,
                "group_lateral_extra_m": max(os_rules["group_lateral_extra_m"],
                                             0.10 + 2 * settings["spawn_jitter_m"] + 1e-6),
            }
        candidate = generate(
            pattern, room, trial, os_rules, list(env.hw_by_human(ids).values()),
            lane_from_wall_m=lane, robot_radius_m=env.limits.radius_m, margin_m=env.planning_margin_m,
            max_human_speed_mps=max_speed, spawn_jitter_m=settings["spawn_jitter_m"],
            seed_namespace=namespace,
        )
    else:
        candidate = open_space_world(pattern, room, trial, settings, rules, env, seed_namespace=namespace)
    zones = semantic_regions(candidate.room_m)
    boundary_zones = {"entrance_west", "entrance_east", "waiting_south", "waiting_north"}
    if pattern == "OS_DISPERSE":
        starts = [h["start"] for h in candidate.humans]
        centre = tuple(sum(axis) / len(starts) for axis in zip(*starts, strict=True))
        if not {"crossing", "waiting_south", "waiting_north"}.intersection(region_membership(zones, centre)):
            raise Rejected("disperse_group_outside_waiting_or_crossing_region")
        if any(not boundary_zones.intersection(region_membership(zones, h["legs"][-1]["target_xy_m"]))
               for h in candidate.humans):
            raise Rejected("disperse_goal_outside_boundary_regions")
    if pattern == "OS_SPLIT" and any(
        "entrance_east" not in region_membership(zones, h["start"])
        or "entrance_west" not in region_membership(zones, h["legs"][-1]["target_xy_m"])
        for h in candidate.humans
    ):
        raise Rejected("split_roster_outside_entrance_regions")
    room_id = candidate.params["room_id"]
    return _tag(replace(
        candidate, case_id=f"os_{pattern[3:].lower()}_{room_id}_v3_sem_t{trial:03d}",
    ))


def _stationary_group(draw, zones, room, count, lane, radius):
    _, length = room
    hx = length / 2
    inset = max(radius + lane, 0.6)
    gathered = draw.u("stationary_group") < 0.5 and count > 1
    group_count = min(count, 3) if gathered else 0
    side = draw.choice("waiting_group_zone", ("waiting_north", "waiting_south"))
    region = zones[side]
    ymin, ymax = max(-room[0] / 2 + inset, region[1]), min(room[0] / 2 - inset, region[3])
    points = []
    if gathered:
        center = zone_draw(draw, "group_center", region, (-hx * 0.55, ymin, hx * 0.55, ymax))
        for i in range(group_count):
            # Three people occupy an arc so they can face the same unoccupied space.
            angle = pi / 2 + (i - (group_count - 1) / 2) * pi / 2
            if side == "waiting_north":
                angle = -angle
            p = center[0] + 0.66 * cos(angle), center[1] + 0.66 * sin(angle)
            if side not in region_membership(zones, p) or not (ymin <= p[1] <= ymax):
                raise Rejected("waiting_group_leaves_region")
            yaw = atan2(center[1] - p[1], center[0] - p[0])
            points.append((p, -pi if yaw == pi else yaw))
    for i in range(group_count, count):
        y_region = side if i % 2 == 0 else (
            "waiting_south" if side == "waiting_north" else "waiting_north"
        )
        x, y = zone_draw(draw, f"waiting_person_{i}", zones[y_region],
                         (-hx + inset, -room[0] / 2 + inset, hx - inset, room[0] / 2 - inset))
        yaw = -pi / 2 if y > 0 else pi / 2
        points.append(((x, y), yaw))
    return points


def _place_boxes(draw, room, endpoints, human_routes, human_clearance, spec, radius, attempts):
    width, length = room
    area = width * length
    edge_low, edge_high = spec["box_edge_m"]
    min_density, max_density = spec["density"]
    n = draw.integer("box_count", max(spec["obstacles"][0], ceil(area * min_density / edge_high**2)),
                     spec["obstacles"][1])
    lower = max(edge_low, sqrt(area * min_density / n))
    boxes, keepout = [], []
    for i in range(n):
        w = draw.uniform(f"box_{i}_width_m", lower, edge_high)
        h = draw.uniform(f"box_{i}_depth_m", lower, edge_high)
        keep_radius = radius + dist((0, 0), (w / 2, h / 2))
        for probe in range(attempts):
            x = draw.uniform(f"box_{i}_x_{probe}_m", -length / 2 + w / 2 + radius, length / 2 - w / 2 - radius)
            y = draw.uniform(f"box_{i}_y_{probe}_m", -width / 2 + h / 2 + radius, width / 2 - h / 2 - radius)
            # Rejection Poisson-disk sampling using each box's inflated circumscribed disc.
            if any(dist((x, y), center) <= keep_radius + r for center, r in keepout):
                continue
            if any(dist((x, y), p) <= keep_radius for p in endpoints):
                continue
            footprint = box(x - w / 2, y - h / 2, x + w / 2, y + h / 2)
            if any(footprint.distance(route) <= human_clearance for route in human_routes):
                continue
            boxes.append((x, y, w, h))
            keepout.append(((x, y), keep_radius))
            break
        else:
            raise Rejected("clutter_poisson_disk_exhausted")
    density = sum(w * h for _, _, w, h in boxes) / area
    if not min_density <= density <= max_density:
        raise Rejected("clutter_density_outside_range")
    return tuple(boxes), density


def _crossing_people(draw, count, zones, room, occupied, robot, env, settings, lane, attempts):
    width, length = room
    hx, hy = length / 2, width / 2
    safe = lane + settings["spawn_jitter_m"] + 0.04
    path = LineString((robot[0], robot[1]))
    inner = (-0.58 * hx, -hy + safe, 0.58 * hx, hy - safe)
    clearance = occupied.buffer(safe) if occupied else None
    hw = list(env.hw_by_human([f"human_{i + 1:02d}" for i in range(count)]).values())
    pairs = []
    for i in range(count):
        source, sink = ("waiting_south", "waiting_north") if i % 2 == 0 else ("waiting_north", "waiting_south")
        for k in range(attempts):
            a = zone_draw(draw, f"spawn_{i}_{k}", zones[source], inner)
            b = zone_draw(draw, f"goal_{i}_{k}", zones[sink], inner)
            line = LineString((a, b))
            if not line.crosses(path):
                continue
            if clearance is not None and clearance.intersects(line):
                continue
            if min(dist(a, robot[0]), dist(b, robot[1])) < hw[i] + env.limits.radius_m + 0.1 + settings["spawn_jitter_m"]:
                continue
            if any(
                _walkers_min_distance((a, b), pair) < hw[i] + hw[j] + 0.1 + 2 * settings["spawn_jitter_m"]
                for j, pair in enumerate(pairs)
            ):
                continue
            pairs.append((a, b))
            break
        else:
            raise Rejected("no_crossing_route_from_semantic_zone")
    speed_range = settings["d_env"]["open_space"]["group_speed_mps"]
    return [_human(i, a, b, draw.uniform(f"walker_{i}_speed_mps", *speed_range)) for i, (a, b) in enumerate(pairs)]


def os_p1_candidate(pattern, nominal, trial, settings, rules, env, *, lane):
    room_id = f"{nominal[0]:g}x{nominal[1]:g}"
    draw = _Draw(f"p1/v3|{pattern}|{room_id}|{trial}")
    room = tuple(v + draw.uniform(f"room_delta_{i}_m", -0.45, 0.45) for i, v in enumerate(nominal))
    width, length = room
    zones = semantic_regions(room)
    bound = (-length / 2 + 0.65, -0.29 * width, length / 2 - 0.65, 0.29 * width)
    start = zone_draw(draw, "robot_start", zones["entrance_west"], bound)
    goal = zone_draw(draw, "robot_goal", zones["entrance_east"], bound)
    if dist(start, goal) < settings["d_env"]["open_space"]["robot_min_straight_m"]:
        raise Rejected("robot_start_goal_below_minimum")
    spec = rules["worlds"][pattern]
    margin = env.planning_margin_m
    radius = env.limits.radius_m + margin
    attempts = rules["spawn_draws"]
    draw.record["room_id"] = room_id
    draw.record["room_nominal_m"] = list(nominal)
    count = draw.integer("moving_people_count", *spec["people"])
    if pattern == "OS_STATIC":
        n = draw.integer("stationary_count", *spec["stationary_people"])
        px = spec["proxy_radius_m"]
        props = _stationary_group(draw, zones, room, n, lane, px)
        pts, yaws = zip(*props)
        for i, p in enumerate(pts):
            if any(dist(p, other) < 2 * px + 0.10 for other in pts[:i]):
                raise Rejected("stationary_proxies_overlap")
            if min(dist(p, start), dist(p, goal)) < px + radius:
                raise Rejected("stationary_proxy_overlaps_robot_endpoint")
        obstacle_shapes = [Point(p).buffer(px, quad_segs=32) for p in pts]
        boxes = ()
        people = _crossing_people(draw, count, zones, room, union_all(obstacle_shapes),
                                  (start, goal), env, settings, lane, attempts)
    else:
        pts, yaws, px = (), (), None
        people = _crossing_people(draw, count, zones, room, None, (start, goal), env, settings, lane, attempts)
        routes = [LineString((h["start"], h["legs"][0]["target_xy_m"])) for h in people]
        boxes, density = _place_boxes(
            draw, room, (start, goal), routes, lane + settings["spawn_jitter_m"] + 0.04,
            spec, radius, attempts,
        )
        draw.record["obstacle_area_fraction"] = density
    robot = _actor("robot", start, goal)
    return _tag(Candidate(
        case_id=f"os_{pattern[3:].lower()}_{room_id}_v3_t{trial:03d}", pattern=pattern,
        room_m=room, trial=trial, pillars_xy_m=list(pts), robot_start=tuple(robot["initial_pose"]),
        robot_goal=goal, humans=people, params=draw.record, pillar_radius_m=px, boxes_xywh_m=boxes,
        static_human_proxy_yaws_rad=tuple(yaws),
    ))
