"""D-ENV E7 (researcher decision 2026-12-06): plan p1-v3 splits and quotas."""

from __future__ import annotations

from collections import Counter
from copy import deepcopy
from fractions import Fraction
from pathlib import Path

import pytest

from narrow_nav.dataset.master_plan import StratifiedMasterPlan
from narrow_nav.dataset.splits import load_split_qa_config

ROOT = Path(__file__).resolve().parents[2]
V2 = ROOT / "configs/dataset/d18_splits_qa_v2.yaml"
ID_CARDS = {"FA", "ND", "BC", "OT", "MG", "OS"}


@pytest.fixture(scope="module")
def plan(p1_catalog):
    return StratifiedMasterPlan(p1_catalog, load_split_qa_config(V2))


def _families(plan, part):
    return [f for f in plan.allocation.by_part[part] if not f.is_reserve]


def test_plan_is_p1_v3_and_holds_only_cases_with_a_witness(plan, p1_catalog):
    assert plan.generator_version == "p1-v3"
    by_id = {c["case_id"]: c for c in p1_catalog["cases"]}
    for family in plan.allocation.families:
        assert by_id[family.case_id]["solvability"]["status"] == "WITNESS"


def test_no_split_leak(plan):
    a = plan.allocation
    ids = [f.family_id for f in a.families]
    assert len(ids) == len(set(ids))
    for part in ("train", "val_id", "test_id"):
        fams = a.by_part[part]
        assert {f.stratum.scenario_card_id for f in fams} == ID_CARDS
        assert "sfm_jupedsim" not in {f.stratum.backend for f in fams}
    assert {f.stratum.scenario_card_id for f in a.by_part["test_ood_scenario_card"]} == {"IN"}
    assert {f.stratum.backend for f in a.by_part["test_ood_backend"]} == {"sfm_jupedsim"}
    assert {f.stratum.scenario_card_id for f in a.by_part["test_ood_backend"]} == ID_CARDS


def test_card_shares_nc_fraction_and_nested_milestones(plan):
    train = plan.allocation.by_part["train"]
    for size in plan.allocation.train_nested_sizes:
        prefix = train[:size]
        cards = Counter(f.stratum.scenario_card_id for f in prefix)
        assert set(cards) == ID_CARDS
        nc = sum(f.stratum.backend == "scripted_noncoop" for f in prefix)
        assert abs(nc / size - 0.2) <= 0.01
        coop = Counter(f.stratum.scenario_card_id for f in prefix if f.stratum.backend != "scripted_noncoop")
        assert max(coop.values()) - min(coop.values()) <= 0.01 * size + 12
    design = plan.allocation.designs["train"]
    coop_share, nc_share = Counter(), Counter()
    for stratum in design.strata():
        target = nc_share if stratum.backend == "scripted_noncoop" else coop_share
        target[stratum.scenario_card_id] += design.target_share(stratum)
    # The cooperative part is shared equally by the six ID cards, and so is NC (20 %): since A2
    # (2026-12-07) the BC NC human follows its wall-avoiding reference path, BC admits NC again.
    assert set(coop_share.values()) == {Fraction(4, 5) / 6}
    assert sum(nc_share.values()) == Fraction(1, 5)
    assert set(nc_share) == ID_CARDS
    assert set(nc_share.values()) == {Fraction(1, 5) / 6}


def test_excluded_cells_hand_their_share_to_the_card(plan, p1_catalog):
    design = plan.allocation.designs["train"]
    h1 = [s for s in design.strata() if (s.backend, s.cooperation_class) == ("orca", "H1")]
    shares = {(s.scenario_card_id, s.corridor_width_m, s.subtype): design.target_share(s) for s in h1}
    one_class = Fraction(4, 5) / 9  # cooperative part over 3 ID backends x H1-H3
    fa = {k: v for k, v in shares.items() if k[0] == "FA"}
    assert 0.9 not in {k[1] for k in fa}  # FA w090 has no witness (E2)
    assert set(fa.values()) == {one_class / 6 / 5}  # its share went to the 5 other FA cells
    mg = {k: v for k, v in shares.items() if k[0] == "MG"}
    assert list(mg) == [("MG", 2.1, "")] and set(mg.values()) == {one_class / 6}
    os_cells = {k for k in shares if k[0] == "OS"}
    # 3 rooms x 4 patterns, minus the cells where ORCA is excluded on every case (B4: an
    # OS_CONVERGE cell whose rendezvous timing fails on ORCA); their share stays in the card.
    orca_cells = {
        ("OS", float(c["width_nominal_m"]), c["os_pattern"]) for c in p1_catalog["cases"]
        if c["scenario_card_id"] == "OS" and "orca" not in c.get("backend_exclusions", {})
    }
    assert os_cells == orca_cells and 10 <= len(os_cells) <= 12
    assert sum(v for k, v in shares.items() if k[0] == "OS") == one_class / 6
    assert plan.allocation.summary()["cards_without_cells"] == []


def test_noncooperative_only_on_cases_with_an_nc_witness(plan, p1_catalog):
    allowed = {c["case_id"]: c["solvability"]["noncooperative_allowed"] for c in p1_catalog["cases"]}
    for family in plan.allocation.families:
        if family.stratum.backend == "scripted_noncoop":
            assert allowed[family.case_id]


def test_a_card_without_cells_is_reported(p1_catalog):
    from narrow_nav.evaluation.scenario_cards import fingerprint

    catalog = deepcopy(p1_catalog)
    catalog["cases"] = [c for c in catalog["cases"] if c["scenario_card_id"] != "MG"]
    catalog["catalog_sha256"] = fingerprint({k: v for k, v in catalog.items() if k != "catalog_sha256"})
    plan = StratifiedMasterPlan(catalog, load_split_qa_config(V2))
    assert plan.allocation.summary()["cards_without_cells"] == ["MG"]
    assert "MG" not in {f.stratum.scenario_card_id for f in plan.allocation.by_part["train"]}


def test_plan_v2_config_is_unchanged_by_the_generalisation(p1_catalog):
    plan = StratifiedMasterPlan(p1_catalog, load_split_qa_config(ROOT / "configs/dataset/d18_splits_qa_v1.yaml"))
    assert plan.generator_version == "p1-v2"
    assert all(f.stratum.subtype == "" for f in plan.allocation.families)
