"""D-ENV E2 (researcher decision 2026-12-06): witness search on constructed problems."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from omegaconf import OmegaConf
from shapely.geometry import Polygon, box

from narrow_nav.dataset.env_rules import RouteLeg, load_env_quantities, nominal_track
from narrow_nav.dataset.human_articulation_profile import load_profile
from narrow_nav.dataset.solvability import (
    HumanBody,
    SearchProblem,
    find_witness,
    solve_case,
    straight_until_contact,
    verify_witness,
)

ROOT = Path(__file__).resolve().parents[2]
SETTINGS = OmegaConf.to_container(OmegaConf.load(ROOT / "configs/dataset/p1_provisional.yaml"))
ENV = load_env_quantities(
    ROOT, SETTINGS, load_profile(ROOT / "configs/dataset/d13_articulated_v4.yaml", repo_root=ROOT)
)
HW = ENV.hw_by_character_m["casual_male"]


def _problem(polygon, start, goal, humans, budget=30.0):
    return SearchProblem(
        polygon=polygon,
        start_xy=start,
        heading_rad=0.0,
        goal_xy=goal,
        goal_tolerance_m=ENV.goal_tolerance_m,
        budget_s=budget,
        margin_m=ENV.planning_margin_m,
        limits=ENV.limits,
        humans=tuple(humans),
    )


def _walker(name, start, goal, speed=0.8, depart=0.0, horizon=40.0):
    return HumanBody(name, nominal_track(start, [RouteLeg(goal, depart)], speed, horizon), HW)


def _check(result, kind):
    assert result["status"] == "WITNESS", result.get("reason")
    witness = result["witness"]
    assert witness["type"] == kind
    assert witness["min_clearance_m"] >= ENV.planning_margin_m - 1e-9
    assert all(vx >= 0.0 for vx, _, _ in witness["actions_vx_vy_omega"])


def test_spatial_witness_passes_beside():
    corridor = box(-5, -1.0, 5, 1.0)
    human = _walker("human_01", (3.0, 0.55), (-5.0, 0.55))
    _check(find_witness(_problem(corridor, (-3.0, -0.4), (3.0, -0.4), [human])), "spatial")


def test_temporal_witness_waits_for_a_crossing_human():
    cross = box(-4, -0.6, 4, 0.6).union(box(-0.6, -4, 0.6, 4))
    human = _walker("human_01", (0.0, -1.6), (0.0, 3.8), speed=0.8)
    _check(find_witness(_problem(cross, (-1.3, 0.0), (3.0, 0.0), [human])), "temporal")


def test_gap_witness_between_two_humans():
    corridor = box(-6, -1.0, 6, 1.0)
    left = _walker("human_01", (4.0, 0.62), (-6.0, 0.62))
    right = _walker("human_02", (4.0, -0.62), (-6.0, -0.62))
    _check(find_witness(_problem(corridor, (-3.0, 0.0), (3.0, 0.0), [left, right])), "gap")


def test_robot_inside_narrow_corridor_facing_noncooperative_human_has_no_witness():
    corridor = box(-6, -0.45, 6, 0.45)
    track = straight_until_contact(corridor, (3.0, 0.09), (-5.5, 0.09), 0.8, HW, 40.0)
    human = HumanBody("human_01", track, HW)
    result = solve_case(_problem(corridor, (-3.0, -0.12), (3.0, -0.12), [human]), [(-3, -0.12), (3, -0.12)])
    assert result["status"] == "UNKNOWN"


def test_waiting_area_outside_the_swept_body_makes_it_solvable():
    # Same narrow head-on, but the robot starts in a wide room before the narrow part.
    world = box(-6, -0.45, 6, 0.45).union(box(-6, -2.0, -2.0, 2.0))
    track = straight_until_contact(world, (3.0, 0.0), (-5.5, 0.0), 0.8, HW, 40.0)
    human = HumanBody("human_01", track, HW)
    result = solve_case(_problem(world, (-3.5, -1.2), (3.0, 0.0), [human]), [(-3.5, -1.2), (-2.0, 0.0), (3, 0.0)])
    _check(result, "temporal")


def test_permanently_standing_human_on_the_only_passage_is_rejected():
    corridor = box(-6, -0.6, 6, 0.6)
    standing = HumanBody("human_01", np.tile([1.0, 0.0], (400, 1)), HW)
    result = solve_case(_problem(corridor, (-3.0, 0.0), (3.0, 0.0), [standing]), [(-3, 0), (3, 0)])
    assert result["status"] == "UNKNOWN"
    entry = result["e2_4"]["humans"]["human_01"]
    assert entry["stationary_spells"][0]["static_connected"] is False
    assert "blocks the only passage" in entry["error"]


def test_verifier_rejects_reversing_and_illegal_acceleration():
    corridor = box(-5, -1.0, 5, 1.0)
    problem = _problem(corridor, (-3.0, 0.0), (3.0, 0.0), [])
    assert "vx" in verify_witness(problem, [[-0.15, 0.0, 0.0]])["errors"]
    assert "acceleration" in verify_witness(problem, [[0.6, 0.0, 0.0]])["errors"]


def test_noncooperative_track_stops_at_first_wall_contact():
    corner = box(0, 0, 5, 1.2).union(box(3.8, 0, 5, 5))
    track = straight_until_contact(corner, (4.4, 4.0), (1.0, 0.6), 0.8, HW, 30.0)
    end = track[-1]
    assert Polygon(corner).buffer(-HW + 1e-6).covers(box(*end, *end).centroid)
    assert np.hypot(*(end - [1.0, 0.6])) > 1.0  # blocked well before its goal


@pytest.fixture(scope="module")
def catalog():
    from narrow_nav.dataset.scenarios import compile_catalog

    return compile_catalog(ROOT, ROOT / "configs/dataset/p1_provisional.yaml")


def test_catalog_holds_only_cases_with_a_verified_witness(catalog):
    from narrow_nav.dataset.env_rules import validate_catalog_env_rules

    validate_catalog_env_rules(catalog)  # re-verifies every stored witness exactly
    assert all(c["solvability"]["status"] == "WITNESS" for c in catalog["cases"])
    reasons = {e["case_id"]: e["reason"] for e in catalog["excluded_cases"]}
    assert {k for k, v in reasons.items() if v == "no_witness"} == {
        "fa_head_on_w090",
        "bc_blind_corner_w090",
        "ot_robot_overtaking_w090",
        "ot_pedestrian_overtaking_w090",
    }
    excluded = next(e for e in catalog["excluded_cases"] if e["case_id"] == "fa_head_on_w090")
    # Every repair was tried in order: 4 spawn variants at each of 4 widths.
    assert len(excluded["details"]["attempts"]) == 16
    for case in catalog["cases"]:
        actions = case["solvability"]["nominal"]["witness"]["actions_vx_vy_omega"]
        assert min(a[0] for a in actions) >= 0.0


def test_widened_cases_keep_their_nominal_width_and_id(catalog):
    widened = {c["case_id"]: c for c in catalog["cases"] if c["env_rules"]["width_delta_m"]}
    assert widened  # the w120 cases need a wider corridor for a witness
    for case_id, case in widened.items():
        assert case_id.endswith(f"w{round(case['width_nominal_m'] * 100):03d}")
        assert case["corridor_geometry"]["corridor_width_m"] == pytest.approx(case["width_actual_m"])
        assert round(case["width_actual_m"] - case["width_nominal_m"], 9) in (0.05, 0.1, 0.15)


def test_validator_rejects_a_case_without_a_valid_witness(catalog):
    from copy import deepcopy

    from narrow_nav.dataset.env_rules import validate_catalog_env_rules

    broken = deepcopy(catalog)
    broken["cases"][0]["solvability"]["nominal"]["witness"]["actions_vx_vy_omega"][0][0] = -0.15
    with pytest.raises(ValueError, match="exact check"):
        validate_catalog_env_rules(broken)
    missing = deepcopy(catalog)
    missing["cases"][0]["solvability"]["status"] = "UNKNOWN"
    with pytest.raises(ValueError, match="no witness"):
        validate_catalog_env_rules(missing)


def test_nc_follows_a_wall_avoiding_reference_path_in_bc(catalog):
    """A2 (2026-12-07): the BC NC human walks the bent reference path of the D13-A lane space,
    keeps r + margin from every wall, and BC admits NC again; straight segments stay straight."""
    from copy import deepcopy

    from narrow_nav.dataset.env_rules import validate_catalog_env_rules
    from narrow_nav.dataset.human_lanes import free_space_polygon
    from narrow_nav.dataset.nc_paths import wall_clearance_m

    layouts = catalog["geometry_by_layout_id"]
    bc = [c for c in catalog["cases"] if c["case_id"].startswith("bc_blind_corner")]
    assert bc
    for case in bc:
        record, paths = case["solvability"], case["noncooperative_reference_paths"]
        assert record["noncooperative_wall_blocked_humans"] == []
        assert record["noncooperative_allowed"] is True, case["case_id"]
        assert record["noncooperative"]["status"] == "WITNESS"
        path = paths["human_01"]
        assert path["straight"] is False and len(path["path_xy_m"]) >= 3
        assert case["backend_configs"]["scripted_noncoop"]["reference_paths_xy_m"] == {
            "human_01": path["path_xy_m"]
        }
        polygon = free_space_polygon(layouts[case["layout_id"]]["free_space_polygon_world_m"])
        required = case["human_lane_rule"]["required_min_wall_distance_m"]
        # Path clearance; the vertex allowance covers the cut of a one-tick chord in a bend.
        assert wall_clearance_m(polygon, path["path_xy_m"]) >= required
        assert path["chord_allowance_m"] > path["chord_sagitta_m"]
    for case in catalog["cases"]:
        if case["case_id"].startswith("fa_head_on"):
            assert case["noncooperative_reference_paths"]["human_01"]["straight"] is True
            assert "reference_paths_xy_m" not in case["backend_configs"]["scripted_noncoop"]
    broken = deepcopy(catalog)
    target = next(c for c in broken["cases"] if c["case_id"] == "bc_blind_corner_w150")
    route = target["actor_route_checks"]["human_01"]["interaction_route_xy_m"]
    target["noncooperative_reference_paths"]["human_01"]["path_xy_m"] = [route[0], route[-1]]
    with pytest.raises(ValueError, match="NC path hits a wall"):
        validate_catalog_env_rules(broken)
