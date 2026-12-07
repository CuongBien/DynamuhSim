"""D18-SPLIT: stratified fixed splits, held-out OOD axes and nested training order (p1-v2)."""

from collections import Counter
from copy import deepcopy
from fractions import Fraction
from pathlib import Path

import pytest

from narrow_nav.dataset.master_plan import MasterEpisodePlan, StratifiedMasterPlan
from narrow_nav.dataset.splits import (
    check_split_isolation,
    diagonal_order,
    load_split_qa_config,
    nested_train_subsets,
    select_release,
)
from narrow_nav.evaluation.scenario_cards import fingerprint

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "configs/dataset/d18_splits_qa_v1.yaml"
CARDS = ("FA", "ND", "BC", "IN", "OT", "MG")
WIDTHS = (0.9, 1.2, 1.5, 1.7, 1.9, 2.1)
BACKENDS = ("orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim", "scripted_noncoop")


def _case(card, width, interaction):
    human = {
        "entity_id": "human_01",
        "pose_world_m_rad": [2.0, 0.0, 0.0],
        "goal_world_m": [-2.0, 0.0],
        "initial_velocity_world_mps_radps": [0.0] * 3,
        "group_id": None,
        "preferred_speed_mps": 0.8,
    }
    return {
        "case_id": f"{card.lower()}_{interaction}_w{int(width * 100):03d}",
        "scenario_card_id": card,
        "interaction": interaction,
        "people_count": 1,
        "world_id": "fixture",
        "layout_id": "layout",
        "geometry_sha256": "fixture",
        "corridor_geometry": {"corridor_width_m": width},
        "shortest_feasible_path_m": 4.0,
        "timeout_s": 20.0,
        "actors": {"robot": {"entity_id": "robot"}, "human_01": human},
        "feasibility": {"classification": "UNKNOWN"},
        "spawn_jitter_m": {"human_01": 0.04},
        "spawn_jitter_direction": {"human_01": [-1, 0]},
        "base_runtime_config": {
            "scenarios": {"humans": [{"id": "human_01", "initial_pose": [2.0, 0.0, 0.0]}]}
        },
        "backend_configs": {b: {"backend": b} for b in BACKENDS},
    }


def fixture_catalog():
    """Lightweight 6-card x 6-width catalog (OT has two interactions), shared with D11 tests."""
    cases = [_case(card, width, "main") for card in CARDS for width in WIDTHS]
    # Two interactions share the OT cells, as the real OT card does.
    cases += [_case("OT", width, "following") for width in WIDTHS]
    catalog = {
        "schema_version": 1,
        "generator_version": "p1-v1",
        "cases": cases,
        "geometry_by_layout_id": {"layout": {"navigable_area_m2": 10.0}},
        "profile": {
            "master_seed": 7,
            "evaluation_families": {"validation": 6, "test": 6},
            "branch_schedules": {
                "reference": {"relative_intervention": None},
                "hold": {"relative_intervention": {"duration_ns": 1_000_000_000}},
            },
            "branch_anchor_candidate_ns": 2_000_000_000,
            "unqualified_cooperation_profiles": ["H1", "H2", "H3"],
            "widths_m": list(WIDTHS),
            "backends": ["orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim"],
        },
    }
    catalog["catalog_sha256"] = fingerprint(catalog)
    return catalog


@pytest.fixture(scope="module")
def catalog():
    return fixture_catalog()


@pytest.fixture(scope="module")
def config():
    return load_split_qa_config(CONFIG)


@pytest.fixture(scope="module")
def plan(catalog, config):
    return StratifiedMasterPlan(catalog, config)


def _with_rate(config, rate):
    changed = deepcopy(config)
    changed["splits"]["over_collection"]["pilot_infra_reject_rate"] = rate
    return changed


def _max_deviation(families, design, key):
    counts = Counter(key(f.stratum) for f in families)
    target = Counter()
    for s in design.strata():
        target[key(s)] += design.target_share(s) * len(families)
    return max(abs(counts.get(k, 0) - v) for k, v in target.items())


LEVELS = {
    "stratum": lambda s: s,
    "class": lambda s: (s.backend, s.cooperation_class),
    "backend": lambda s: s.backend,
    "cooperation_class": lambda s: s.cooperation_class,
    "card": lambda s: s.scenario_card_id,
    "width": lambda s: s.corridor_width_m,
}


def test_s01_quotas_and_family_unit(plan):
    a = plan.allocation
    assert {part: len(f) for part, f in a.by_part.items()} == {
        "val_id": 500,
        "test_id": 500,
        "test_ood_backend": 500,
        "test_ood_scenario_card": 500,
        "train": 10_000,
    }
    assert len(a.families) == 12_000
    assert plan.total_records == 12_000 * len(plan.schedules)
    # Members of one family are contiguous and share family/split group and split.
    first, second = plan.record(1), plan.record(2)
    assert first["branch_family_id"] == second["branch_family_id"] == first["split_group_id"]
    assert first["split"] == second["split"] == "val_id"
    assert first["branch"]["name"] != second["branch"]["name"]
    with pytest.raises(ValueError):
        plan.record(plan.total_records + 1)


def test_s02_no_family_leak_and_held_out_conditions(plan, config):
    records = [plan.record(2 * i + 1) for i in range(len(plan.allocation.families))]
    report = check_split_isolation(records, config)
    assert report["families_per_split"] == {
        "val_id": 500,
        "test_id": 500,
        "test_ood": 1000,
        "train": 10_000,
    }
    by_part = Counter(r["split_assignment"]["part"] for r in records)
    assert by_part["test_ood_backend"] == by_part["test_ood_scenario_card"] == 500
    sfm = [r for r in records if r["backend"] == "sfm_jupedsim"]
    held_card = [r for r in records if r["scenario_card_id"] == "IN"]
    assert {r["split_assignment"]["ood_axis"] for r in sfm} == {"backend"}
    assert {r["split_assignment"]["ood_axis"] for r in held_card} == {"scenario_card"}
    # Backend axis: H1-H3 on training cards only; card axis: ID backends with H1-H3 and NC.
    assert {r["cooperation_profile_candidate"] for r in sfm} == {"H1", "H2", "H3"}
    assert {r["scenario_card_id"] for r in sfm} == set(CARDS) - {"IN"}
    assert {r["backend"] for r in held_card} == {
        "orca",
        "avm_jupedsim",
        "csm_jupedsim",
        "scripted_noncoop",
    }
    assert {r["cooperation_profile_candidate"] for r in held_card} == {"H1", "H2", "H3", "NC"}
    # NC and H1-H3 are present in every split.
    for split in ("train", "val_id", "test_id", "test_ood"):
        classes = {r["cooperation_profile_candidate"] for r in records if r["split"] == split}
        assert classes == {"H1", "H2", "H3", "NC"}, split


def test_s03_id_proportions_match_training(plan):
    a = plan.allocation
    for part in ("val_id", "test_id", "train", "test_ood_backend", "test_ood_scenario_card"):
        families = a.by_part[part]
        design = a.designs[part]
        for level in ("stratum", "class", "cooperation_class"):
            assert _max_deviation(families, design, LEVELS[level]) < 1, (part, level)
        assert _max_deviation(families, design, LEVELS["card"]) <= 2, part
    train = a.by_part["train"]
    shares = Counter(f.stratum.backend for f in train)
    assert shares["scripted_noncoop"] == 2000  # NC 20 %
    for backend in ("orca", "avm_jupedsim", "csm_jupedsim"):
        assert abs(shares[backend] - Fraction(8000, 3)) < 1  # 26.7 % each
    assert a.designs["val_id"] is a.designs["train"] is a.designs["test_id"]


def test_s04_nested_train_subsets_are_prefixes_and_balanced(plan):
    a = plan.allocation
    subsets = nested_train_subsets(a, excluded=set())
    assert sorted(subsets) == [2000, 5000, 10_000]
    assert subsets[10_000] == a.by_part["train"]
    for small, large in ((2000, 5000), (5000, 10_000)):
        assert subsets[large][:small] == subsets[small]
    design = a.designs["train"]
    for size, families in subsets.items():
        assert len(families) == size
        for level in ("stratum", "class", "cooperation_class", "backend", "card"):
            assert _max_deviation(families, design, LEVELS[level]) < 2, (size, level)
        assert _max_deviation(families, design, LEVELS["width"]) < 0.01 * size / 6 + 4
        nc = sum(f.stratum.cooperation_class == "NC" for f in families)
        assert abs(nc - size / 5) <= 1


def test_s05_stratum_order_follows_family_id_hash_and_rotates_cases(plan):
    a = plan.allocation
    by_stratum = {}
    for family in a.by_part["train"]:
        by_stratum.setdefault(family.stratum, []).append(family)
    for stratum, families in by_stratum.items():
        ranks = [f.stratum_rank for f in families]
        assert ranks == list(range(len(families)))
        ids = [f.family_id for f in families]
        assert ids == sorted(ids)
        cases = a.cell_cases[(stratum.scenario_card_id, stratum.corridor_width_m, stratum.subtype)]
        if stratum.backend == "scripted_noncoop":  # D-ENV E2.5: NC only on NC-capable cases
            cases = [c for c in cases if a.nc_allowed[c]]
        assert [f.case_id for f in families] == [
            cases[i % len(cases)] for i in range(len(families))
        ]
    ot = Counter(f.case_id for f in a.by_part["train"] if f.stratum.scenario_card_id == "OT")
    assert max(ot.values()) - min(ot.values()) <= 6


def test_s06_rejections_are_replaced_in_the_same_stratum(catalog, config):
    plan = StratifiedMasterPlan(catalog, _with_rate(config, "0.1"))
    a = plan.allocation
    summary = a.summary()
    assert summary["train"]["reserve_families"] > 0
    train = a.by_part["train"]
    main = [f for f in train if not f.is_reserve]
    assert len(main) == 10_000
    excluded = {f.family_id for f in main[::37]}
    subsets = nested_train_subsets(a, excluded)
    assert [len(subsets[s]) for s in (2000, 5000, 10_000)] == [2000, 5000, 10_000]
    assert not excluded & {f.family_id for f in subsets[10_000]}
    assert subsets[10_000][:5000] == subsets[5000]
    # Same per-stratum counts as without rejections: replacements come from the same stratum.
    baseline = nested_train_subsets(a, set())
    for size in subsets:
        assert Counter(f.stratum for f in subsets[size]) == Counter(
            f.stratum for f in baseline[size]
        )
    # Fixed evaluation sets keep their stratum composition too.
    val = select_release(a.by_part["val_id"], a.designs["val_id"], 500, set())
    val_excl = {val[0].family_id, val[7].family_id}
    replaced = select_release(a.by_part["val_id"], a.designs["val_id"], 500, val_excl)
    assert Counter(f.stratum for f in replaced) == Counter(f.stratum for f in val)


def test_s07_shortage_without_reserve_is_reported(plan):
    a = plan.allocation
    first = a.by_part["val_id"][0]
    same = [f.family_id for f in a.by_part["val_id"] if f.stratum == first.stratum]
    with pytest.raises(ValueError, match="collect reserve families"):
        select_release(a.by_part["val_id"], a.designs["val_id"], 500, set(same))


def test_s08_deterministic_and_versioned(catalog, config, plan):
    again = StratifiedMasterPlan(catalog, config)
    assert again.plan_id == plan.plan_id
    assert again.allocation.families == plan.allocation.families
    assert again.record(777) == plan.record(777)
    assert plan.record(777)["generator_version"] == "p1-v2"
    assert plan.record(777)["schema_version"] == 2
    assert plan.plan_id != MasterEpisodePlan(catalog).plan_id
    changed = deepcopy(config)
    changed["splits"]["quotas"]["val_id"] = 400
    assert StratifiedMasterPlan(catalog, changed).plan_id != plan.plan_id
    # Seeds are unique per family.
    seeds = {plan.record(2 * i + 1)["episode_seed"] for i in range(0, 12_000, 7)}
    assert len(seeds) == len(range(0, 12_000, 7))


def test_s09_snapshot_build_verify_and_extend(plan, tmp_path):
    small = tmp_path / "plan_1200.jsonl"
    header = plan.write_snapshot(small, 1200)
    assert header["generator_version"] == "p1-v2"
    assert header["split_parts"]["over_collection"] == "PENDING_PILOT_REJECT_RATE"
    verified = plan.verify_snapshot(small)
    assert verified["verified_records"] == 1200
    assert verified["coverage"]["families_by_split"] == {"val_id": 500, "test_id": 100}
    larger = tmp_path / "plan_4000.jsonl"
    plan.write_snapshot(larger, 4000, previous=small)
    report = plan.verify_snapshot(larger)["coverage"]
    assert report["fixed_eval_included"] is True
    assert report["families_by_split"] == {"val_id": 500, "test_id": 500, "test_ood": 1000}


def test_s10_config_and_catalog_guards(catalog, config):
    bad = deepcopy(config)
    bad["splits"]["held_out"]["backend"]["backend"] = "orca"
    with pytest.raises(ValueError, match="held-out backend"):
        StratifiedMasterPlan(catalog, bad)
    bad = deepcopy(config)
    bad["splits"]["held_out"]["scenario_card"]["scenario_card_id"] = "XX"
    with pytest.raises(ValueError, match="not in the catalog"):
        StratifiedMasterPlan(catalog, bad)
    stale = deepcopy(catalog)
    for case in stale["cases"]:
        case["backend_configs"].pop("scripted_noncoop")
    stale["catalog_sha256"] = fingerprint({k: v for k, v in stale.items() if k != "catalog_sha256"})
    with pytest.raises(ValueError, match="requalify the catalog"):
        StratifiedMasterPlan(stale, config)


def test_s11_diagonal_order_is_balanced_bijection():
    cells = diagonal_order(list("ABCDE"), [0.9, 1.2, 1.5, 1.7, 1.9, 2.1])
    assert len(set(cells)) == 30
    for start in range(26):
        assert len({c for c, _ in cells[start : start + 5]}) == 5
    for start in range(25):
        assert len({w for _, w in cells[start : start + 6]}) == 6
    square = diagonal_order([0, 1, 2], ["a", "b", "c"])
    assert len(set(square)) == 9


def test_s12_real_catalog_allocation(p1_catalog, config):
    plan = StratifiedMasterPlan(p1_catalog, config)
    a = plan.allocation
    train_cards = {f.stratum.scenario_card_id for f in a.by_part["train"]}
    # D-ENV E7: OS (open space) is an ID card next to FA, ND, BC, OT and MG.
    assert train_cards == {"FA", "ND", "BC", "OT", "MG", "OS"}
    ood_cases = {f.case_id for f in a.by_part["test_ood_scenario_card"]}
    assert ood_cases and all(case.startswith("in_") for case in ood_cases)
    # Every catalog case of a training card is used in training.
    expected = {c["case_id"] for c in p1_catalog["cases"] if c["scenario_card_id"] != "IN"}
    assert {f.case_id for f in a.by_part["train"]} == expected
    record = plan.record(1)
    assert record["resolved_runtime_config"]["humans"]["backend"] == record["backend"]
