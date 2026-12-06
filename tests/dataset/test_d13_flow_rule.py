"""D13 flow rule (researcher decision 2026-12-06): no counter-flow pair of humans on lanes
closer than S_pair; narrow MG cases become co-directional with staggered spawns."""

from __future__ import annotations

from copy import deepcopy
from itertools import pairwise
from pathlib import Path

import pytest

from narrow_nav.dataset.human_articulation_profile import (
    counterflow_pair_spacing,
    load_profile,
)
from narrow_nav.dataset.human_lanes import (
    check_human_flow,
    validate_catalog_human_lanes,
)
from narrow_nav.dataset.scenarios import compile_catalog

ROOT = Path(__file__).resolve().parents[2]
P1 = ROOT / "configs/dataset/p1_provisional.yaml"


@pytest.fixture(scope="module")
def catalogs(tmp_path_factory):
    with_rule = compile_catalog(ROOT, P1)
    legacy = tmp_path_factory.mktemp("p1") / "p1_without_flow_rule.yaml"
    text = P1.read_text(encoding="utf-8")
    start = text.index("human_flow_rule:")
    end = text.index("\n", text.index("co_directional_min_spawn_gap_m", start)) + 1
    legacy.write_text(text[:start] + text[end:], encoding="utf-8")
    without_rule = compile_catalog(ROOT, legacy)
    return {c["case_id"]: c for c in with_rule["cases"]}, {
        c["case_id"]: c for c in without_rule["cases"]
    }, with_rule


def _humans(case):
    return {k: v for k, v in case["actors"].items() if k != "robot"}


def test_s_pair_comes_from_the_profile():
    profile = load_profile(ROOT / "configs/dataset/d13_articulated_v3.yaml")
    assert counterflow_pair_spacing(profile) == pytest.approx(2 * 0.35539184119800915)


def test_narrow_mg_has_no_counter_flow_and_staggered_spawns(catalogs):
    cases, _, _ = catalogs
    for case_id in ("mg_small_group_w090", "mg_small_group_w120"):
        case = cases[case_id]
        assert case["human_flow_rule"]["flow_mode"] == "co_directional_narrow"
        humans = _humans(case)
        assert all(h["goal_world_m"][0] > h["pose_world_m_rad"][0] for h in humans.values())
        xs = sorted(h["pose_world_m_rad"][0] for h in humans.values())
        gaps = [b - a for a, b in pairwise(xs)]
        assert min(gaps) - 2 * 0.04 >= 1.0 - 1e-9
        check_human_flow(case, case["human_flow_rule"])


def test_wider_mg_and_other_cards_keep_their_roster(catalogs):
    cases, legacy, _ = catalogs
    for case_id, case in cases.items():
        if case_id in ("mg_small_group_w090", "mg_small_group_w120"):
            continue
        assert case["human_flow_rule"]["flow_mode"] == "as_authored"
        assert case["actors"] == legacy[case_id]["actors"], case_id
    # MG >= 1.5 m keeps its counter-flow lanes: they are at least S_pair apart.
    w150 = _humans(cases["mg_small_group_w150"])
    assert w150["human_03"]["goal_world_m"][0] < w150["human_03"]["pose_world_m_rad"][0]


def test_validator_rejects_counter_flow_and_short_gaps(catalogs):
    cases, _, catalog = catalogs
    validate_catalog_human_lanes(catalog)
    bad = deepcopy(cases["mg_small_group_w090"])
    h = bad["actors"]["human_03"]
    h["pose_world_m_rad"][0], h["goal_world_m"][0] = h["goal_world_m"][0], h["pose_world_m_rad"][0]
    with pytest.raises(ValueError, match="counter-flow"):
        check_human_flow(bad, bad["human_flow_rule"])
    close = deepcopy(cases["mg_small_group_w090"])
    close["actors"]["human_02"]["pose_world_m_rad"][0] = -2.0  # 0.9 m behind human_01's spawn
    close["actors"]["human_02"]["goal_world_m"][0] = 3.5
    with pytest.raises(ValueError, match="spawn gap"):
        check_human_flow(close, close["human_flow_rule"])
    missing = deepcopy(catalog)
    del missing["cases"][0]["human_flow_rule"]
    with pytest.raises(ValueError, match="missing human_flow_rule"):
        validate_catalog_human_lanes(missing)
