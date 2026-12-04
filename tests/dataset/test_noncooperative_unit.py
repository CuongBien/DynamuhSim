"""Unit tests for the scripted_noncoop (NC) control in the master plan and provenance."""

from collections import Counter
from copy import deepcopy

import pytest

from narrow_nav.dataset.cooperation import (
    NATIVE_ENGINES,
    NONCOOPERATIVE_CLASS,
    NONCOOPERATIVE_ENGINE,
    filter_plan_combinations,
    resolve_noncooperative_provenance,
)
from narrow_nav.dataset.master_plan import Coverage, MasterEpisodePlan
from narrow_nav.evaluation.scenario_cards import fingerprint

CARDS = ("FA", "ND", "BC", "IN", "OT", "MG")
APERTURES = (0.9, 1.2, 1.5, 1.7, 1.9, 2.1)
BACKENDS = (*NATIVE_ENGINES, NONCOOPERATIVE_ENGINE)
NONCOOPERATIVE = {
    "backend": NONCOOPERATIVE_ENGINE,
    "candidate_class": NONCOOPERATIVE_CLASS,
    "assignment_slots": 3,
}


def _case(card, aperture):
    human = {
        "entity_id": "human_01",
        "pose_world_m_rad": [2.0, 0.0, 0.0],
        "goal_world_m": [-2.0, 0.0],
        "initial_velocity_world_mps_radps": [0.0] * 3,
        "group_id": None,
        "preferred_speed_mps": 0.8,
    }
    return {
        "case_id": card,
        "scenario_card_id": card,
        "interaction": card,
        "people_count": 1,
        "world_id": "fixture",
        "layout_id": "layout",
        "geometry_sha256": "fixture",
        "corridor_geometry": {"corridor_width_m": aperture},
        "shortest_feasible_path_m": 4.0,
        "timeout_s": 20.0,
        "actors": {"robot": {"entity_id": "robot"}, "human_01": human},
        "feasibility": {"classification": "UNKNOWN"},
        "spawn_jitter_m": {"human_01": 0.04},
        "spawn_jitter_direction": {"human_01": [-1, 0]},
        "base_runtime_config": {
            "scenarios": {
                "humans": [{"id": "human_01", "initial_pose": [2.0, 0.0, 0.0]}]
            }
        },
        "backend_configs": {
            backend: {"id": backend, "backend": backend, "speed_mps": 0.8}
            for backend in BACKENDS
        },
    }


def _plan(noncooperative=NONCOOPERATIVE):
    profile = {
        "master_seed": 7,
        "evaluation_families": {"validation": 6, "test": 6},
        "branch_schedules": {
            "reference": {"relative_intervention": None},
            "hold": {"relative_intervention": {"duration_ns": 1_000_000_000}},
        },
        "branch_anchor_candidate_ns": 2_000_000_000,
        "unqualified_cooperation_profiles": ["H1", "H2", "H3"],
        "widths_m": list(APERTURES),
        "backends": list(NATIVE_ENGINES),
    }
    if noncooperative is not None:
        profile["noncooperative"] = noncooperative
    catalog = {
        "schema_version": 1,
        "generator_version": "p1-v1",
        "cases": [_case(card, width) for card, width in zip(CARDS, APERTURES)],
        "geometry_by_layout_id": {"layout": {"navigable_area_m2": 10.0}},
        "profile": profile,
    }
    catalog["catalog_sha256"] = fingerprint(catalog)
    return MasterEpisodePlan(catalog)


def test_noncooperative_slots_are_spread_evenly_and_native_order_is_kept():
    plan = _plan()
    control = (NONCOOPERATIVE_CLASS, NONCOOPERATIVE_ENGINE)
    assert len(plan.assignments) == 15
    assert [i for i, item in enumerate(plan.assignments) if item == control] == [
        4,
        9,
        14,
    ]
    assert [item for item in plan.assignments if item != control] == list(
        _plan(None).assignments
    )


def test_plan_without_noncooperative_block_is_unchanged():
    plan = _plan(None)
    assert len(plan.assignments) == 12
    assert NONCOOPERATIVE_ENGINE not in {backend for _, backend in plan.assignments}


def test_noncooperative_share_is_one_fifth_over_a_full_rotation():
    plan = _plan()
    families = 15 * len(CARDS)
    records = list(plan.records(1, families * len(plan.schedules)))
    by_family = {record["branch_family_id"]: record["backend"] for record in records}
    counts = Counter(by_family.values())
    assert len(by_family) == families
    # Three of 15 slots go to each of the five engines, so every one gets 20%.
    assert counts == dict.fromkeys(BACKENDS, families // 5)


def test_noncooperative_appears_in_fixed_validation_and_test_families():
    plan = _plan()
    split_backends = {
        record["split"]: set()
        for record in plan.records(1, 24)
        if record["split"] != "train"
    }
    for record in plan.records(1, 24):
        if record["split"] != "train":
            split_backends[record["split"]].add(record["backend"])
    assert (
        NONCOOPERATIVE_ENGINE in split_backends["validation"] | split_backends["test"]
    )


def test_noncooperative_record_uses_scripted_noncoop_runtime_and_nc_label():
    plan = _plan()
    record = next(
        record
        for record in plan.records(1, 180)
        if record["backend"] == NONCOOPERATIVE_ENGINE
    )
    assert record["cooperation_profile_candidate"] == NONCOOPERATIVE_CLASS
    assert (
        record["resolved_runtime_config"]["humans"]["backend"] == NONCOOPERATIVE_ENGINE
    )
    assert {
        actor["cooperation_profile_candidate"]
        for actor in record["human_init_state"]["actors"]
    } == {NONCOOPERATIVE_CLASS}
    coverage = Coverage(plan, 180)
    for item in plan.records(1, 180):
        coverage.add(item)
    report = coverage.report()
    assert report["marginals"]["backend"][NONCOOPERATIVE_ENGINE] > 0
    # Six cases x (12 distinct native slots + one NC combination).
    assert report["eligible_combinations"] == 6 * 13


def test_plan_filter_passes_nc_control_and_rejects_nc_with_native_profiles(
    cooperation_config,
):
    items = [
        {"backend": NONCOOPERATIVE_ENGINE, "cooperation_profile": "NC"},
        {"backend": NONCOOPERATIVE_ENGINE, "cooperation_profile": "H1"},
        {
            "backend": NONCOOPERATIVE_ENGINE,
            "cooperation_profile": "NC",
            "motion_variant": "stop_go_turn",
        },
        {"backend": "orca", "cooperation_profile": "H3"},
    ]
    result = filter_plan_combinations(cooperation_config, items)
    assert [item["release_eligibility"] for item in result["eligible"]] == [
        "QUALIFIED_NONCOOPERATIVE_CONTROL",
        "QUALIFIED_LOCAL_TASK_09_02",
    ]
    assert [item["exclusion_reason"] for item in result["excluded"]] == [
        "noncooperative_control_has_only_nc_steady",
        "noncooperative_control_has_only_nc_steady",
    ]


def test_noncooperative_provenance_is_ground_truth_only_and_has_no_schedule():
    case = _case("FA", 0.9)
    provenance = resolve_noncooperative_provenance(
        case, preferred_speeds_mps={"human_01": 1.0}
    )
    entry = provenance["human_01"]
    assert entry["reaction_class_gt"] == "NC"
    assert entry["reaction_class_gt_channel"] == "ground_truth_only"
    assert entry["inference_feature"] is False
    assert entry["motion_engine"] == NONCOOPERATIVE_ENGINE
    assert entry["parameters"]["preferred_speed_mps"] == 1.0
    assert entry["parameters"]["robot_awareness"] == "none"
    assert entry["desired_motion_capability"]["available"] is False
    assert entry["parameters"]["engine_parameters"] == {"speed_mps": 0.8}
    assert "exogenous_schedule" not in entry["parameters"]
    untouched = deepcopy(case)
    resolve_noncooperative_provenance(untouched)
    assert untouched == case


def test_noncooperative_provenance_needs_backend_config():
    case = _case("FA", 0.9)
    del case["backend_configs"][NONCOOPERATIVE_ENGINE]
    with pytest.raises(KeyError):
        resolve_noncooperative_provenance(case)
