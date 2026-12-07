"""D-ENV E1 (researcher decision 2026-12-06): one moving human below W_multi_min; MG only in
cells that allow several humans; values follow the D13 profile."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path

import pytest
from omegaconf import OmegaConf

from narrow_nav.dataset.env_rules import validate_catalog_env_rules
from narrow_nav.dataset.human_lanes import validate_catalog_human_lanes
from narrow_nav.dataset.scenarios import compile_catalog

ROOT = Path(__file__).resolve().parents[2]
P1 = ROOT / "configs/dataset/p1_provisional.yaml"
PROFILE = ROOT / "configs/dataset/d13_articulated_v4.yaml"


@pytest.fixture(scope="module")
def catalog():
    return compile_catalog(ROOT, P1)


def test_no_case_has_two_humans_below_w_multi_min(catalog):
    validate_catalog_env_rules(catalog)
    validate_catalog_human_lanes(catalog)
    for case in catalog["cases"]:
        rules = case["env_rules"]
        if rules["roster_rule"] == "open_space":
            continue  # E1 governs corridors only
        if rules["width_actual_m"] < rules["w_multi_min_m"]:
            assert case["people_count"] == 1, case["case_id"]
        # The recorded value is the E0 formula over the humans sharing a cross-section.
        shared = rules["shared_cross_section_humans"]
        hw = catalog["env_quantities"]["hw_by_character_m"]
        chars = [hw[rules["character_by_human"][h]] for h in shared]
        assert rules["w_multi_min_m"] == pytest.approx(
            sum(2 * c for c in chars) + rules["d_robot_m"] + (len(shared) + 2) * rules["planning_margin_m"]
        )
    # FA w090: E1 keeps one human (every E2 attempt then finds no witness).
    fa = next(e for e in catalog["excluded_cases"] if e["case_id"] == "fa_head_on_w090")
    assert fa["reason"] == "no_witness"
    assert {a["people_count"] for a in fa["details"]["attempts"]} == {1}


def test_mg_only_where_several_humans_fit(catalog):
    mg = [c for c in catalog["cases"] if c["scenario_card_id"] == "MG"]
    assert [c["case_id"] for c in mg] == ["mg_small_group_w210"]
    assert all(c["env_rules"]["multi_human_allowed"] for c in mg)
    excluded = {
        e["case_id"]: e for e in catalog["excluded_cases"] if e["reason"] == "corridor_below_multi_min"
    }
    assert set(excluded) == {f"mg_small_group_w{w}" for w in ("090", "120", "150", "170", "190")}


def test_validator_rejects_two_humans_below_the_minimum(catalog):
    bad = deepcopy(catalog)
    case = next(c for c in bad["cases"] if c["case_id"] == "in_crossing_w090")
    case["people_count"] = 2
    with pytest.raises(ValueError, match="below W_multi_min"):
        validate_catalog_env_rules(bad)


def test_narrower_characters_open_more_mg_cells(tmp_path, catalog):
    # Fixture profile: both walk half-widths 0.28 m (and the clip max with them).
    text = PROFILE.read_text(encoding="utf-8")
    text = text.replace("0.35539184119800915", "0.28").replace("0.30820898041201744", "0.28")
    profile = tmp_path / "profile.yaml"
    profile.write_text(text, encoding="utf-8")
    p1 = tmp_path / "p1.yaml"
    settings = OmegaConf.load(P1)
    settings.human_articulation_profile = str(profile)
    settings.d_env.open_space = None  # corridors only: E1 does not govern OS rooms
    settings.d_env.witness_replay_record = None  # a fixture catalog: the record covers the real one
    OmegaConf.save(settings, p1)
    narrow = compile_catalog(ROOT, p1)
    mg = {c["case_id"] for c in narrow["cases"] if c["scenario_card_id"] == "MG"}
    assert len(mg) > 1
    case = next(c for c in narrow["cases"] if c["case_id"] == "mg_small_group_w210")
    shared = case["env_rules"]["shared_cross_section_humans"]
    assert case["env_rules"]["w_multi_min_m"] == pytest.approx(
        len(shared) * 0.56 + 0.36 + (len(shared) + 2) * 0.05
    )
