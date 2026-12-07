"""A2 (researcher 2026-12-07): scripted_noncoop v2 follows the wall-avoiding reference path.

* Invariant: every non-BC case that admits NC and whose reference paths are straight gives
  the same human commands, bit for bit, as the version 1 motion (``ScriptedHumanBackend``,
  the class version 1 was), on the human control loop (100 ms, the simulator's human
  motion limiter, positions integrated from the limited velocity).
* BC: the NC human reaches its goal on the bent path, and the executed one-tick chords keep
  ``r + margin`` from every wall.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from shapely.geometry import LineString, box

from narrow_nav.core.metadata import SnapshotMetadata
from narrow_nav.core.protocols import HumanBackendConfig
from narrow_nav.core.states import HumanContext, HumanState
from narrow_nav.core.types import Point2D, Pose2D, Timestamp, Velocity2D
from narrow_nav.humans.scripted import ScriptedHumanBackend
from narrow_nav.humans.scripted_noncoop import ScriptedNonCooperativeHumanBackend
from narrow_nav.simulation.human_motion import HumanMotionLimits

DT_NS = 100_000_000
LIMITS = HumanMotionLimits(1.4, 1.5)


def _loop(backend, params, humans, *, seconds, tolerance=0.1):
    """Human control loop; returns the request bytes per tick and the positions."""
    ids = tuple(sorted(humans))
    backend.reset(HumanBackendConfig(params, DT_NS, tolerance, LIMITS.max_acceleration_mps2,
                                     max_speed_mps=LIMITS.max_speed_mps), 7, ids)
    pos = {h: np.array(humans[h][0], dtype=np.float64) for h in ids}
    vel = {h: Velocity2D(0.0, 0.0) for h in ids}
    trace, track = [], {h: [tuple(pos[h])] for h in ids}
    for k in range(int(seconds * 10)):
        ts = Timestamp(k, k * DT_NS)
        stamp = SnapshotMetadata("a2:0", 1, ts)
        states = tuple(
            HumanState(h, Pose2D(float(pos[h][0]), float(pos[h][1]), 0.0), vel[h],
                       Point2D(*humans[h][1]), stamp.timestamp)
            for h in ids
        )
        context = HumanContext(stamp, "robot", Pose2D(-50.0, -50.0, 0.0), Velocity2D(0, 0), 0.25, 0.25, states)
        requests = backend.propose(context)
        trace.append(repr([(r.entity_id, r.velocity.linear_x, r.velocity.linear_y) for r in requests]))
        for r in requests:
            vel[r.entity_id] = LIMITS.limit(r.velocity, vel[r.entity_id], DT_NS)
            pos[r.entity_id] = pos[r.entity_id] + np.array([vel[r.entity_id].linear_x, vel[r.entity_id].linear_y]) * 0.1
            track[r.entity_id].append(tuple(pos[r.entity_id]))
    return trace, {h: np.asarray(v) for h, v in track.items()}


def test_bent_path_reaches_the_goal_and_its_chords_keep_the_lane():
    from narrow_nav.dataset.nc_paths import noncooperative_reference_path

    corner = box(0, 0, 5, 1.2).union(box(3.8, 0, 5, 5))
    lane, required = 0.3564, 0.3554
    ref = noncooperative_reference_path(corner, (4.4, 4.0), (1.0, 0.6), lane_m=lane, speed_mps=0.8, dt_s=0.1)
    assert not ref["straight"] and ref["min_wall_clearance_m"] >= lane
    params = {"speed_mps": 0.8, "reference_paths_xy_m": {"h": ref["path_xy_m"]}}
    _, track = _loop(ScriptedNonCooperativeHumanBackend(), params, {"h": ((4.4, 4.0), (1.0, 0.6))}, seconds=20)
    xy = track["h"]
    assert math.dist(xy[-1], (1.0, 0.6)) <= 0.1
    assert corner.boundary.distance(LineString(xy)) >= required


def test_straight_paths_store_nothing_and_match_version_1():
    params = {"speed_mps": 0.8}
    humans = {"a": ((0.0, 0.0), (5.0, 1.0)), "b": ((5.0, 3.0), (-2.0, 0.5))}
    v2, _ = _loop(ScriptedNonCooperativeHumanBackend(), params, humans, seconds=12)
    v1, _ = _loop(ScriptedHumanBackend(), params, humans, seconds=12)
    assert v2 == v1


@pytest.fixture(scope="module")
def nc_cases(p1_catalog):
    return [c for c in p1_catalog["cases"] if c["solvability"]["noncooperative_allowed"]]


def _humans(case):
    return {
        h: (tuple(case["actor_route_checks"][h]["interaction_route_xy_m"][0]),
            tuple(case["actor_route_checks"][h]["interaction_route_xy_m"][-1]))
        for h in case["actors"] if h != "robot"
    }


def test_every_straight_non_bc_nc_case_is_bit_identical_to_version_1(nc_cases):
    checked, bent = 0, []
    for case in nc_cases:
        if case["scenario_card_id"] == "BC":
            continue
        params = case["backend_configs"]["scripted_noncoop"]
        if params.get("reference_paths_xy_m"):
            bent.append(case["case_id"])
            continue
        seconds = float(case["timeout_s"])
        v2, _ = _loop(ScriptedNonCooperativeHumanBackend(), params, _humans(case), seconds=seconds)
        v1, _ = _loop(ScriptedHumanBackend(), params, _humans(case), seconds=seconds)
        assert v2 == v1, case["case_id"]
        checked += 1
    assert checked >= 40
    # Outside BC only OS rooms with pillars carry bent paths (their straight line passes a
    # pillar closer than the lane distance); every corridor card stays straight.
    assert all(c.startswith("os_") for c in bent), bent


def test_bc_nc_reaches_its_goal_and_keeps_r_plus_margin(nc_cases, p1_catalog):
    from narrow_nav.dataset.human_lanes import free_space_polygon

    layouts = p1_catalog["geometry_by_layout_id"]
    bc = [c for c in nc_cases if c["scenario_card_id"] == "BC"]
    assert len(bc) >= 4
    for case in bc:
        polygon = free_space_polygon(layouts[case["layout_id"]]["free_space_polygon_world_m"])
        params = case["backend_configs"]["scripted_noncoop"]
        humans = _humans(case)
        _, track = _loop(ScriptedNonCooperativeHumanBackend(), params, humans, seconds=float(case["timeout_s"]))
        required = case["human_lane_rule"]["required_min_wall_distance_m"]
        for h, xy in track.items():
            assert math.dist(xy[-1], humans[h][1]) <= 0.1, case["case_id"]
            assert polygon.boundary.distance(LineString(xy)) >= required, case["case_id"]
