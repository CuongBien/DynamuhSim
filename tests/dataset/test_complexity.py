"""Pre-collection complexity tag (researcher 2026-12-07 PM): four factors from the scenario
description, tertile groups, score 0-8, tier easy/medium/hard; a report tag that never selects."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from omegaconf import OmegaConf
from shapely.geometry import box

from narrow_nav.dataset.complexity import (
    FACTORS,
    assign,
    cut_points,
    group,
    mean_free_width,
    turns_over,
)

ROOT = Path(__file__).resolve().parents[2]
P1 = ROOT / "configs/dataset/p1_provisional.yaml"


def test_turns_count_a_rounded_corner_once():
    assert turns_over([(0, 0), (5, 0)], threshold_deg=40, simplify_m=0.05) == 0
    assert turns_over([(0, 0), (3, 0), (3, 3)], threshold_deg=40, simplify_m=0.05) == 1
    arc = [(3 + 0.4 * np.sin(a), 0.4 - 0.4 * np.cos(a)) for a in np.linspace(0, np.pi / 2, 17)]
    path = [(0, 0), *arc, (3.4, 3.0)]
    assert turns_over(path, threshold_deg=40, simplify_m=0.05) == 1
    assert turns_over([(0, 0), (3, 0), (6, 0.5)], threshold_deg=40, simplify_m=0.05) == 0  # 9.5 deg


def test_free_width_on_a_corridor_centreline():
    corridor = box(0, -0.6, 10, 0.6)
    assert mean_free_width(corridor, [(2, 0), (8, 0)], 0.05) == pytest.approx(1.2)


def test_tertile_groups_scores_and_tiers():
    assert cut_points([1, 2, 3, 4, 5, 6]) == pytest.approx([2.6666666, 4.3333333])
    assert [group(v, [2.0, 4.0]) for v in (1, 2, 3, 4, 5)] == [0, 0, 1, 1, 2]
    cases = [{"case_id": f"c{k}"} for k in range(9)]
    factors = {f"c{k}": {"path_length_m": k, "turns_over_threshold": k % 3, "humans_near_path": k,
                         "mean_free_width_m": 9 - k} for k in range(9)}
    rules = {"version": "complexity_v1", "near_human_radius_m": 3.0, "turn_threshold_deg": 40.0,
             "path_simplify_m": 0.05, "width_sample_step_m": 0.05, "thresholds": None}
    block = assign(cases, factors, rules)
    # Narrower free width is harder: c8 (width 1) scores 2 on that factor, c0 (width 9) scores 0.
    assert cases[8]["complexity"]["factor_scores"]["mean_free_width_m"] == 2
    assert cases[0]["complexity"]["factor_scores"]["mean_free_width_m"] == 0
    assert all(0 <= c["complexity"]["complexity_score"] <= 8 for c in cases)
    assert set(block["tier_counts"]) == {"easy", "medium", "hard"}
    # Frozen cut points (a later catalog) reproduce the same tags.
    frozen = [{"case_id": c["case_id"]} for c in cases]
    assign(frozen, factors, {**rules, "thresholds": block["thresholds"]})
    assert [c["complexity"] for c in frozen] == [c["complexity"] for c in cases]


def test_every_catalog_case_is_tagged_and_records_carry_it(p1_catalog):
    from narrow_nav.dataset.master_plan import MasterEpisodePlan

    block = p1_catalog["complexity"]
    assert block["source"] == "derived_from_this_catalog_quantiles" and set(block["thresholds"]["factors"]) == set(FACTORS)
    tiers = [c["complexity"]["complexity_tier"] for c in p1_catalog["cases"]]
    assert set(tiers) == {"easy", "medium", "hard"} and len(tiers) == len(p1_catalog["cases"])
    for case in p1_catalog["cases"]:
        tag = case["complexity"]
        assert tag["use"] == "report_and_stratified_evaluation_only"
        assert sum(tag["factor_scores"].values()) == tag["complexity_score"]
    bc = next(c for c in p1_catalog["cases"] if c["case_id"] == "bc_blind_corner_w150")
    assert bc["complexity"]["factors"]["turns_over_threshold"] >= 1
    fa = next(c for c in p1_catalog["cases"] if c["case_id"] == "fa_head_on_w150")
    assert fa["complexity"]["factors"]["turns_over_threshold"] == 0
    assert fa["complexity"]["factors"]["humans_near_path"] == 1
    record = next(MasterEpisodePlan(p1_catalog).records(1, 8))
    case = next(c for c in p1_catalog["cases"] if c["case_id"] == record["case_id"])
    assert record["complexity"]["complexity_tier"] == case["complexity"]["complexity_tier"]


def test_the_tag_never_changes_the_case_set(p1_catalog, tmp_path):
    from narrow_nav.dataset.scenarios import compile_catalog

    p1 = OmegaConf.load(P1)
    p1.d_env.complexity = None
    path = tmp_path / "p1_no_complexity.yaml"
    OmegaConf.save(p1, path)
    untagged = compile_catalog(ROOT, path)
    assert [c["case_id"] for c in untagged["cases"]] == [c["case_id"] for c in p1_catalog["cases"]]
    assert untagged["excluded_cases"] == p1_catalog["excluded_cases"]
    assert untagged["complexity"] is None and all("complexity" not in c for c in untagged["cases"])
