from collections import Counter
from itertools import pairwise
from math import dist, hypot

import pytest

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.types import Twist2D
from narrow_nav.dataset.master_plan import MasterEpisodePlan, attempt_key
from tests.native_jupedsim import skip_unless_native_backend


def _case(catalog, case_id):
    return next(case for case in catalog["cases"] if case["case_id"] == case_id)


def _record(catalog, case_id, backend=None):
    plan = MasterEpisodePlan(catalog)
    size = len(plan.cases) * len(plan.assignments) * len(plan.schedules)
    return next(
        record
        for record in plan.records(1, size)
        if record["case_id"] == case_id
        and (backend is None or record["backend"] == backend)
    )


def _engine(catalog, record):
    from narrow_nav.dataset.scenarios import prepare_episode
    from narrow_nav.humans.registry import create_human_backend
    from narrow_nav.simulation.mujoco_engine import MuJoCoEngine

    config = prepare_episode(record, catalog)
    engine = MuJoCoEngine(human_backend=create_human_backend(record["backend"]))
    engine.load(config)
    return engine


def _step(engine, observation, twist=(0.0, 0.0, 0.0)):
    return engine.step(
        RobotAction("robot", Twist2D(*twist), observation.stamp.timestamp)
    )


def test_t01_catalog_covers_interactions_six_widths_and_four_feasibility_classes(
    p1_catalog, emit_evidence
):
    from narrow_nav.dataset.geometry import position_at

    catalog = p1_catalog
    cases = catalog["cases"]
    widths = {0.9, 1.2, 1.5, 1.7, 1.9, 2.1}
    cards = {"FA", "ND", "BC", "IN", "OT", "MG", "OS"}
    assert {case["scenario_card_id"] for case in cases} == cards
    assert {case["world_id"] for case in cases} == {
        "corridor",
        "benchmark_doorway",
        "blind_corner",
        "benchmark_intersection",
        "open_space",
    }
    # D-ENV (2026-12-06): E1 keeps MG only where W >= W_multi_min (w210); E2 excludes the
    # cells without a witness (FA and BC at w090). Strata use the nominal width.
    expected = {"MG": {2.1}, "FA": widths - {0.9}, "BC": widths - {0.9}, "OS": {6.0, 8.0, 10.0}}
    for card in cards:
        assert {
            case["width_nominal_m"] for case in cases if case["scenario_card_id"] == card
        } == expected.get(card, widths)
    assert {e["reason"] for e in catalog["excluded_cases"]} == {
        "corridor_below_multi_min",
        "no_witness",
        # B4 + B2 (2026-12-07): an OS case whose every backend pair is excluded by the replay.
        "all_backends_excluded",
    }
    corridor_cases = [c for c in cases if c["scenario_card_id"] != "OS"]
    assert {case["people_count"] for case in corridor_cases} == {1, 5}
    assert {c["people_count"] for c in cases if c["scenario_card_id"] == "OS"} <= {2, 3, 4, 5, 6}
    groups = Counter(case["feasibility"]["classification"] for case in cases)
    assert set(groups) == {
        "SPATIALLY_FEASIBLE",
        "TEMPORALLY_FEASIBLE",
        "INFEASIBLE_UNDER_DECLARED_CONSTRAINTS",
        "UNKNOWN",
    }
    assert all(
        case["benchmark_binding_approval"]
        and case["benchmark_card_id"].startswith(case["scenario_card_id"])
        for case in cases
    )
    corner = _case(catalog, "bc_blind_corner_w150")["feasibility"]
    assert corner["robot_human_spawn_los_clear"] is False
    assert corner["robot_turn_and_human_visible_at_robot_elbow"] is True
    assert (
        _case(catalog, "in_crossing_w090")["feasibility"][
            "simultaneous_min_pair_clearance_m"
        ]
        < 0
    )

    for kind, first, second in (
        ("robot_overtaking", "robot", "human_01"),
        ("pedestrian_overtaking", "human_01", "robot"),
    ):
        witness = _case(catalog, f"ot_{kind}_w210")["feasibility"]["witness"]
        routes = witness["actor_timed_paths_world"]
        assert witness["min_pair_clearance_after_spawn_envelope_m"] > 0
        assert routes[first][0][1][0] < routes[second][0][1][0]
        both_moving = min(routes[first][-1][0], routes[second][-1][0]) - 0.1
        assert (
            position_at(routes[first], both_moving)[0]
            > position_at(routes[second], both_moving)[0]
        )
    following = _case(catalog, "ot_following_w090")["feasibility"]["witness"]
    assert following["robot_wait_s"] == 0
    assert following["min_pair_clearance_after_spawn_envelope_m"] > 0
    assert _case(catalog, "mg_small_group_w210")["feasibility"]["witness"] is not None
    assert "mg_small_group_w090" in {e["case_id"] for e in catalog["excluded_cases"]}
    narrow = _case(catalog, "nd_doorway_wait_w090")["corridor_geometry"]["pbl6_pair_screen"]
    wide = _case(catalog, "fa_head_on_w210")["corridor_geometry"]["pbl6_pair_screen"]
    assert (
        narrow["runtime_disc_profile_slack_m"]
        < 0
        < wide["runtime_disc_profile_slack_m"]
    )
    emit_evidence(
        "t01_catalog",
        {
            "classes": groups,
            "cases": [
                {
                    "case_id": case["case_id"],
                    "width_m": case["corridor_geometry"]["corridor_width_m"],
                    "layout": case["layout_id"],
                    "feasibility": case["feasibility"],
                    "people_count": case["people_count"],
                }
                for case in cases
            ],
        },
    )


def test_t02_native_collision_geometry_and_all_static_paths(p1_catalog, emit_evidence):
    from shapely.geometry import LineString, Point, Polygon

    from narrow_nav.dataset.geometry import Footprint

    layouts = p1_catalog["geometry_by_layout_id"]
    evidence = []
    for case in p1_catalog["cases"]:
        geometry = layouts[case["layout_id"]]
        assert case["geometry_sha256"] == geometry["geometry_sha256"]
        shape = geometry["free_space_polygon_world_m"]
        polygon = Polygon(shape["exterior"], shape["holes"])
        assert polygon.area == pytest.approx(geometry["navigable_area_m2"])
        corridor = case["corridor_geometry"]
        if case["scenario_card_id"] != "OS":  # OS rooms have no corridor bottleneck
            assert min(
                section["min_width_m"] for section in corridor["bottlenecks"]
            ) == pytest.approx(corridor["corridor_width_m"])
        assert geometry["robot_reference_centre_area_m2"] < polygon.area
        min_wall = float("inf")
        for actor_id, actor in case["actors"].items():
            footprint = actor["footprint"]
            outer = Footprint.from_measurement(
                footprint, footprint["runtime_guard_radius_m"]
            )
            yaw = actor["pose_world_m_rad"][2]
            route = case["actor_route_checks"][actor_id]
            path = route["static_shortest_path_xy_m"]
            assert tuple(path[0]) == tuple(actor["pose_world_m_rad"][:2])
            assert tuple(path[-1]) == tuple(actor["goal_world_m"])
            assert LineString(path).length == pytest.approx(
                route["static_shortest_path_m"]
            )
            assert LineString(path).length + 1e-10 >= dist(path[0], path[-1])
            assert actor["initial_velocity_world_mps_radps"] == [0.0, 0.0, 0.0]
            for a, b in pairwise(path):
                assert polygon.contains(outer.sweep(a, b, yaw))
            assert route["static_path_min_wall_clearance_m"] > 0
            min_wall = min(min_wall, route["static_path_min_wall_clearance_m"])
        robot = case["actors"]["robot"]["footprint"]
        human = case["actors"]["human_01"]["footprint"]
        assert robot["body_x_width_m"] == pytest.approx(0.240)
        assert robot["body_y_width_m"] == pytest.approx(0.227)
        assert human["body_y_width_m"] == pytest.approx(0.500)
        assert case["timeout_s"] == pytest.approx(
            case["base_runtime_config"]["experiments"]["duration_ns"] / 1e9
        )
        dt = case["base_runtime_config"]["simulation"]["control_dt_ns"] / 1e9
        exact = 2 * case["shortest_feasible_path_m"] / 0.35
        assert -1e-10 <= case["timeout_s"] - exact < dt + 1e-10
        evidence.append(
            {
                "case_id": case["case_id"],
                "map_area_m2": polygon.area,
                "min_static_actor_wall_clearance_m": min_wall,
                "robot_path_m": case["shortest_feasible_path_m"],
                "timeout_s": case["timeout_s"],
            }
        )
    # D-ENV E2: FA/BC w090 have no witness; the same geometry facts hold at w150.
    assert _case(p1_catalog, "fa_head_on_w150")[
        "shortest_feasible_path_m"
    ] == pytest.approx(6.0)
    corner = _case(p1_catalog, "bc_blind_corner_w150")
    assert (
        corner["shortest_feasible_path_m"]
        > corner["actor_route_checks"]["robot"]["static_path_lower_bound_m"]
    )
    corner_shape = layouts[corner["layout_id"]]["free_space_polygon_world_m"]
    corner_free = Polygon(corner_shape["exterior"], corner_shape["holes"])
    assert corner_free.contains(
        Point(-2.8, 0.8)
    )  # Existing bay stays in the compiled map.
    assert all(
        x > 0
        for x, _ in corner["actor_route_checks"]["robot"]["interaction_route_xy_m"]
    )
    emit_evidence("t02_geometry", evidence)


@pytest.mark.parametrize(
    "case_id",
    [
        "fa_head_on_w150",
        "nd_doorway_wait_w090",
        "bc_blind_corner_w150",
        "in_crossing_w120",
        "ot_following_w090",
        "ot_robot_overtaking_w210",
        "ot_pedestrian_overtaking_w210",
        "mg_small_group_w210",
    ],
)
def test_t01_generated_case_resets_and_moves_in_mujoco(
    p1_catalog, case_id, emit_evidence
):
    record = _record(p1_catalog, case_id)
    skip_unless_native_backend(record["backend"])
    engine = _engine(p1_catalog, record)
    try:
        observation = engine.reset()
        reset = engine.get_ground_truth()
        metadata = engine.get_metadata()
        actual = (reset.robot, *reset.humans)
        expected = (record["robot_init_state"], *record["human_init_state"]["actors"])
        for actor, pact in zip(actual, expected, strict=True):
            assert actor.entity_id == pact["entity_id"]
            assert (actor.pose.x, actor.pose.y, actor.pose.yaw) == pytest.approx(
                pact["pose_world_m_rad"], abs=1e-8
            )
            assert actor.velocity.linear_x == actor.velocity.linear_y == 0
        assert metadata.human_backend_id == record["backend"]
        assert (
            metadata.human_backend_seed
            == record["seed_streams"]["human_backend"]["global"]
        )
        assert attempt_key(record, metadata.episode)
        for _ in range(8):
            step = _step(engine, observation, (0.20, 0.0, 0.0))
            observation = step.observation
            assert not step.contacts and step.end_reason is None
        robot_delta = hypot(
            step.ground_truth.robot.pose.x - reset.robot.pose.x,
            step.ground_truth.robot.pose.y - reset.robot.pose.y,
        )
        assert robot_delta > 0.01
        human_deltas = [
            hypot(new.pose.x - old.pose.x, new.pose.y - old.pose.y)
            for new, old in zip(step.ground_truth.humans, reset.humans, strict=True)
        ]
        assert all(delta > 0.01 for delta in human_deltas)
        emit_evidence(
            f"t01_native_{case_id}",
            {
                "planned_id": record["planned_id"],
                "attempt": attempt_key(record, metadata.episode),
                "backend": metadata.human_backend_id,
                "backend_version": metadata.human_backend_version,
                "model_sha256": metadata.model_sha256,
                "ticks": observation.stamp.timestamp.tick,
                "robot_displacement_m": robot_delta,
                "human_displacements_m": human_deltas,
            },
        )
    finally:
        engine.close()


def test_t03_wait_outside_door_and_counterexample_proof(p1_catalog, emit_evidence):
    wait_case = _case(p1_catalog, "nd_doorway_wait_w090")
    witness = wait_case["feasibility"]["witness"]
    assert wait_case["feasibility"]["classification"] == "TEMPORALLY_FEASIBLE"
    assert wait_case["feasibility"]["simultaneous_min_pair_clearance_m"] < 0
    opening = wait_case["corridor_geometry"]["bottlenecks"][0]
    (jamb,) = [
        segment
        for segment in opening["sections"]
        if segment["width_m"] == pytest.approx(0.9)
    ]
    left_edge = jamb["span_m"][0]
    robot_at_wait = witness["doorway"]["wait_xy_m"]
    assert (
        robot_at_wait[0]
        + wait_case["actors"]["robot"]["footprint"]["outer_disc_radius_m"]
        < left_edge
    )
    assert (
        witness["doorway"]["human_centre_crosses_at_s"]
        < witness["robot_wait_s"]
        < witness["doorway"]["robot_centre_crosses_at_s"]
    )
    assert witness["min_pair_clearance_after_spawn_envelope_m"] > 0
    blocked = _case(p1_catalog, "nd_doorway_centerline_counterexample_w090")
    proof = blocked["feasibility"]["infeasibility_proof"]
    assert (
        blocked["feasibility"]["classification"]
        == "INFEASIBLE_UNDER_DECLARED_CONSTRAINTS"
    )
    assert proof["start_order_m"] < 0 < proof["goal_order_m"]
    assert proof["fixed_y_m"] == 0
    assert all(
        route["interaction_route_swept_clear"]
        for route in blocked["actor_route_checks"].values()
    )
    record = _record(p1_catalog, wait_case["case_id"], "orca")
    engine = _engine(p1_catalog, record)
    try:
        observation = engine.reset()
        human_cross, robot_cross = None, None
        min_clearance, max_wait_drift = float("inf"), 0.0
        while True:
            ns = observation.stamp.timestamp.time_ns
            if ns < 8_500_000_000:
                twist = (0.0, 0.0, 0.0)
            elif ns < 11_000_000_000:
                twist = (0.0, 0.30, 0.0)
            else:
                twist = (0.40, 0.0, 0.0)
            step = _step(engine, observation, twist)
            observation = step.observation
            after = observation.stamp.timestamp.time_ns
            truth = step.ground_truth
            human, robot = truth.humans[0].pose, truth.robot.pose
            if human.x <= 0 and human_cross is None:
                human_cross = after
            if robot.x >= 0 and robot_cross is None:
                robot_cross = after
            if ns < 8_500_000_000:
                assert robot.x + 0.18 < left_edge
                max_wait_drift = max(
                    max_wait_drift, dist(robot_at_wait, (robot.x, robot.y))
                )
            assert not step.contacts and step.human_motion_blocked_substeps == 0
            min_clearance = min(
                min_clearance,
                step.clearance.robot_human_m,
                step.clearance.robot_wall_m,
                step.clearance.human_wall_m,
            )
            if step.end_reason:
                break
        assert human_cross < 8_500_000_000 < robot_cross
        assert step.end_reason == "goal_reached" and step.terminated
        assert max_wait_drift < 0.01 and min_clearance > 0
        emit_evidence(
            "t03_doorway",
            {
                "backend": record["backend"],
                "planned_id": record["planned_id"],
                "witness": witness,
                "jamb_span_m": jamb["span_m"],
                "counterexample": proof,
                "native_human_cross_time_ns": human_cross,
                "native_robot_cross_time_ns": robot_cross,
                "native_min_sampled_clearance_m": min_clearance,
                "native_max_wait_drift_m": max_wait_drift,
                "native_terminal_tick": observation.stamp.timestamp.tick,
                "native_end_reason": step.end_reason,
            },
        )
    finally:
        engine.close()


@pytest.mark.parametrize(
    ("twist", "expected"),
    [
        ((0.5, 0.0, 0.0), "robot_contact"),
        ((0.0, 0.0, 0.0), "time_budget"),
    ],
)
def test_t03_native_outcome_is_observed_and_separate_from_feasibility(
    p1_catalog, twist, expected, emit_evidence
):
    record = _record(p1_catalog, "nd_doorway_wait_w090", "orca")
    assert record["feasibility_class"] == "TEMPORALLY_FEASIBLE"
    assert "end_reason" not in record
    engine = _engine(p1_catalog, record)
    try:
        observation = engine.reset()
        while True:
            step = _step(engine, observation, twist)
            observation = step.observation
            if step.end_reason:
                break
        assert step.end_reason == expected
        assert step.truncated == (expected == "time_budget")
        assert step.terminated == (expected == "robot_contact")
        assert bool(step.contacts) == (expected == "robot_contact")
        emit_evidence(
            f"t03_outcome_{expected}",
            {
                "case_id": record["case_id"],
                "end_reason": expected,
                "planned_id": record["planned_id"],
                "tick": observation.stamp.timestamp.tick,
                "robot_body_twist": twist,
                "terminal_contacts": [event.kind for event in step.contacts],
            },
        )
    finally:
        engine.close()


@pytest.mark.parametrize(
    "backend", ["orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim"]
)
def test_t04_multi_human_ids_survive_native_reset_step_and_retry(
    p1_catalog, backend, emit_evidence
):
    skip_unless_native_backend(backend)
    record = _record(p1_catalog, "mg_small_group_w210", backend)
    expected = tuple(
        human["entity_id"] for human in record["human_init_state"]["actors"]
    )
    assert expected == tuple(f"human_{index:02d}" for index in range(1, 6))
    assert [actor["group_id"] for actor in record["human_init_state"]["actors"]] == [
        "group_01",
        "group_01",
        None,
        None,
        None,
    ]
    engine = _engine(p1_catalog, record)
    try:
        traces, attempts = [], []
        for _ in range(2):
            observation = engine.reset()
            metadata = engine.get_metadata()
            attempts.append(attempt_key(record, metadata.episode))
            assert metadata.human_backend_id == backend
            history = []
            for _ in range(5):
                step = _step(engine, observation)
                observation = step.observation
                assert (
                    tuple(human.entity_id for human in step.ground_truth.humans)
                    == expected
                )
                assert step.limited.entity_ids == ("robot", *expected)
                history.append(step.ground_truth.humans)
            traces.append(history)
        assert attempts[0] != attempts[1]
        assert traces[0] == traces[1]
        emit_evidence(
            f"t04_roster_{backend}",
            {
                "backend": backend,
                "actors": expected,
                "retry_trace_exact": True,
                "attempt_ids": attempts,
                "ticks": len(traces[0]),
            },
        )
    finally:
        engine.close()


def test_t08_first_prefix_reports_coverage_and_missing_combinations(
    p1_catalog, emit_evidence
):
    from narrow_nav.dataset.master_plan import Coverage

    plan = MasterEpisodePlan(p1_catalog)
    reports = {}
    # D-ENV: 88 catalog cases (OS added) need a 3000-record prefix for full coverage.
    for count in (12, 100, 3000):
        coverage = Coverage(plan, count)
        for record in plan.records(1, count):
            coverage.add(record)
        reports[count] = coverage.report()
        # 6 P1 cards + OS (D-ENV E4); the first 12 records reach the 6 corridor cards only.
        assert len(reports[count]["marginals"]["card"]) == (6 if count == 12 else 7)
        # 4 native human engines + the scripted_noncoop control (NC, 20% of slots).
        assert len(reports[count]["marginals"]["backend"]) == 5
        # H1/H2/H3 candidates + the NC ground-truth class.
        assert len(reports[count]["marginals"]["profile_candidate"]) == 4
    assert reports[100]["fixed_eval_included"]
    assert reports[100]["observed_combinations"] < reports[100]["eligible_combinations"]
    assert reports[100]["out_of_catalog_interaction_width_combinations"]
    assert (
        reports[3000]["observed_combinations"] == reports[3000]["eligible_combinations"]
    )
    emit_evidence("t08_coverage", reports)


@pytest.mark.parametrize(
    ("case_id", "drive", "limit", "event"),
    [
        ("fa_head_on_w210", (0.45, 0.0, 0.0), 18, "opposing_order_swap"),
        ("ot_robot_overtaking_w210", (0.55, 0.0, 0.0), 15, "robot_overtakes"),
        ("ot_pedestrian_overtaking_w210", (0.35, 0.0, 0.0), 15, "human_overtakes"),
        ("ot_following_w090", (0.40, 0.0, 0.0), 15, "no_order_swap"),
        ("bc_blind_corner_w150", (0.42, 0.0, 0.0), 20, "line_of_sight_emergence"),
        ("in_crossing_w120", (0.45, 0.0, 0.0), 21, "human_then_robot_cross"),
    ],
)
def test_t01_native_interaction_events(
    p1_catalog, case_id, drive, limit, event, emit_evidence
):
    from omegaconf import OmegaConf
    from shapely.geometry import LineString, Polygon

    from narrow_nav.dataset.scenarios import prepare_episode
    from narrow_nav.humans.registry import create_human_backend
    from narrow_nav.simulation.mujoco_engine import MuJoCoEngine

    record = _record(p1_catalog, case_id, "orca")
    config = prepare_episode(record, p1_catalog)
    speed_override = None
    if event == "robot_overtakes":
        # 08F OT robot_overtaking fixture, outside the PBL6 planned preferred range.
        # The locked P1 record and its backend parameters are left intact.
        speed_override = 0.4
        config = OmegaConf.merge(config, {"humans": {"speed_mps": speed_override}})
    geometry = p1_catalog["geometry_by_layout_id"][record["layout_id"]][
        "free_space_polygon_world_m"
    ]
    polygon = Polygon(geometry["exterior"], geometry["holes"])
    engine = MuJoCoEngine(human_backend=create_human_backend("orca"))
    engine.load(config)
    try:
        observation = engine.reset()
        reset = engine.get_ground_truth()
        start_gap = reset.robot.pose.x - reset.humans[0].pose.x
        if event == "line_of_sight_emergence":
            assert not polygon.covers(
                LineString(
                    (
                        (reset.robot.pose.x, reset.robot.pose.y),
                        (reset.humans[0].pose.x, reset.humans[0].pose.y),
                    )
                )
            )
        event_time, human_cross, robot_cross = None, None, None
        event_speeds = None
        min_clearance = float("inf")
        while observation.stamp.timestamp.time_ns < limit * 1_000_000_000:
            now = observation.stamp.timestamp.time_ns
            twist = drive
            if event == "line_of_sight_emergence" and now >= 8_600_000_000:
                twist = (0.0, 0.4, 0.0)
            if event == "human_then_robot_cross" and now < 9_000_000_000:
                twist = (0.0, 0.0, 0.0)
            step = _step(engine, observation, twist)
            observation = step.observation
            clock = observation.stamp.timestamp.time_ns
            robot, human = step.ground_truth.robot, step.ground_truth.humans[0]
            assert not step.contacts
            min_clearance = min(
                min_clearance, step.clearance.robot_human_m, step.clearance.robot_wall_m
            )
            if event == "no_order_swap":
                assert robot.pose.x < human.pose.x
            elif event == "line_of_sight_emergence":
                line = LineString(
                    ((robot.pose.x, robot.pose.y), (human.pose.x, human.pose.y))
                )
                if event_time is None and polygon.covers(line):
                    event_time = clock
            elif event == "human_then_robot_cross":
                if human_cross is None and human.pose.y >= 0:
                    human_cross = clock
                if robot_cross is None and robot.pose.x >= 0:
                    robot_cross = clock
            elif event_time is None and (robot.pose.x - human.pose.x) * start_gap < 0:
                event_time = clock
                event_speeds = (
                    hypot(robot.velocity.linear_x, robot.velocity.linear_y),
                    hypot(human.velocity.linear_x, human.velocity.linear_y),
                )
            if step.end_reason:
                break
        if event == "human_then_robot_cross":
            assert human_cross < robot_cross
        elif event != "no_order_swap":
            assert event_time is not None
            if event_speeds:
                assert min(event_speeds) > 0.05
        assert min_clearance > 0
        assert step.end_reason == "goal_reached"
        emit_evidence(
            f"t01_event_{case_id}",
            {
                "case_id": case_id,
                "event": event,
                "event_time_ns": event_time,
                "speeds_at_order_swap_mps": event_speeds,
                "human_cross_ns": human_cross,
                "robot_cross_ns": robot_cross,
                "native_preferred_speed_override_mps": speed_override,
                "minimum_native_clearance_m": min_clearance,
                "end_reason": step.end_reason,
                "elapsed_ns": observation.stamp.timestamp.time_ns,
            },
        )
    finally:
        engine.close()


def test_t03_counterexample_runtime_can_leave_declared_route(p1_catalog, emit_evidence):
    record = _record(p1_catalog, "nd_doorway_centerline_counterexample_w090", "orca")
    assert record["feasibility_class"] == "INFEASIBLE_UNDER_DECLARED_CONSTRAINTS"
    engine = _engine(p1_catalog, record)
    try:
        obs = engine.reset()
        lateral = 0
        while True:
            step = _step(engine, obs, (0.55, 0.0, 0.0))
            obs = step.observation
            human = step.ground_truth.humans[0]
            lateral = max(lateral, abs(human.pose.y))
            if step.end_reason:
                break
        assert lateral > 0.1
        assert step.end_reason == "goal_reached"
        # Which agent clears the jamb first depends on the episode seed (the NC control
        # slots changed the plan's seed order), so only the order-free outcome is gated:
        # the robot finishes while the human is still short of its own goal.
        human_goal_distance = hypot(
            human.pose.x - human.goal.x, human.pose.y - human.goal.y
        )
        assert human_goal_distance > 0.5
        assert not step.contacts
        emit_evidence(
            "t03_counterexample_native",
            {
                "case_id": record["case_id"],
                "max_human_lateral_displacement_m": lateral,
                "robot_mission_outcome": step.end_reason,
                "human_goal_achieved": False,
                "human_goal_distance_m": human_goal_distance,
                "human_past_doorway_at_robot_goal": human.pose.x < 0,
                "terminal_human_xy_m": (human.pose.x, human.pose.y),
                "terminal_tick": obs.stamp.timestamp.tick,
            },
        )
    finally:
        engine.close()


def test_t02_reject_unlocked_record_and_invalid_native_spawn_and_goal(p1_catalog):
    from copy import deepcopy

    from omegaconf import OmegaConf

    from narrow_nav.core.errors import ConfigurationError
    from narrow_nav.dataset.scenarios import prepare_episode
    from narrow_nav.evaluation.scenario_cards import fingerprint
    from narrow_nav.simulation.world_builder import build_world

    reference = _record(p1_catalog, "fa_head_on_w210")
    invalid = deepcopy(reference)
    invalid["resolved_runtime_config"]["scenarios"]["robot"]["goal"] = [3.0, 2.0]
    with pytest.raises(ValueError, match="fingerprint"):
        prepare_episode(invalid, p1_catalog)
    # Even a rehashed payload must still pass actual builder checks.
    invalid["config_sha256"] = fingerprint(invalid["resolved_runtime_config"])
    with pytest.raises(ConfigurationError, match="robot.goal"):
        prepare_episode(invalid, p1_catalog)
    invalid_spawn = OmegaConf.create(reference["resolved_runtime_config"])
    invalid_spawn.scenarios.humans[
        0
    ].initial_pose = invalid_spawn.scenarios.robot.initial_pose
    with pytest.raises(ConfigurationError, match="initial footprints overlap"):
        build_world(invalid_spawn)
