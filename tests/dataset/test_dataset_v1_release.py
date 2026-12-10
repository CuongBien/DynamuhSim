"""Acceptance gates of the frozen dataset v1: catalog p1/v5 and plan p1-v8 (refrozen 2026-12-09).

* p1/v1-v4 stay byte-identical; p1/v5 holds every p1/v4 case payload unchanged.
* Every p1-v8 record runs the approved articulated D13 profile (0 fixed_cylinder rows) with
  its H1-H3 cooperation block; the collector check accepts each one.
* Every p1-v8 record ends an episode with the P5 goal test (epsilon_g, d <= epsilon_g), from one
  source; p1-v8 keeps the p1-v7 families, splits and seeds.
* The 5k + 2,000 milestone is cut into shared batches covering every family once.
* Excluded cases (native reset failures) receive 0 families and have a replacement.
* Splits, caps, NC share, nested training prefixes and the IN/SFM held-out axes hold.
"""

import json
from collections import Counter, defaultdict
from copy import deepcopy
from hashlib import sha256
from pathlib import Path

import pytest

from narrow_nav.dataset.catalog_release import release_blockers, verify_catalog_release
from narrow_nav.dataset.collection_assignment import (
    build_assignment,
    load_assignment_config,
)
from narrow_nav.dataset.collection_runtime import check_collection_runtime
from narrow_nav.dataset.goal_termination import (
    check_goal_termination,
    goal_termination_pin,
)
from narrow_nav.dataset.layout_diversity import ND_COUNTEREXAMPLE
from narrow_nav.dataset.master_plan import StratifiedMasterPlan
from narrow_nav.dataset.scenarios import prepare_episode
from narrow_nav.dataset.splits import (
    check_split_isolation,
    nested_train_subsets,
    select_release,
)
from narrow_nav.evaluation.p5_protocol import load_p5_protocol_config

ROOT = Path(__file__).resolve().parents[2]
RELEASES = ROOT / "data/catalogs/p1"
FROZEN = {
    "v1/catalog.json": "92d024292aa80db530ca76510a7b69aa43e616df867187b525164e11102c05fc",
    "v1/MANIFEST.json": "b05d7b2c0ffd75c037748f0183bdd1ee2b938a9023b8ec90655214f6685793ca",
    "v2/catalog.json": "1b4348d62f4a0e5e2b5ca58e2eef0fd8bb75d8414337343f2454edc0664803c0",
    "v2/MANIFEST.json": "0894f9b841a66bb7ed97c32dffc1614876b36c80f6430773f7c1c1bd7e2045fd",
    "v3/catalog.json": "13ee25c2bc48b7682443faf620a0864d1cef2f7abc3d5520bf6cf3ba7c46eb17",
    "v3/MANIFEST.json": "385f39837c249c16e86f268b3d0ae1b0ea605b4696389df16768b7670c003cda",
    "v4/catalog.json": "798938aeff77e994e481df3ae167b8ea1815d7a0b97aa79ef20976a057d11210",
    "v4/MANIFEST.json": "468fa7a9e2ae6c496673deffb19e7347e6c17bd23d15765b8dcfbbf8bc751e41",
}


@pytest.fixture(scope="module")
def catalog():
    path = RELEASES / "v5/catalog.json"
    if not path.is_file():
        pytest.fail(f"missing the dataset v1 release {path}")
    assert verify_catalog_release(path, repo=ROOT)
    return json.loads(path.read_bytes())


@pytest.fixture(scope="module")
def plan(catalog):
    plan = StratifiedMasterPlan(catalog, catalog["dataset_v1_release"]["split_config"])
    # As in the plan CLI preflight: the header records the release path and file digest.
    plan.catalog_release = verify_catalog_release(RELEASES / "v5/catalog.json", repo=ROOT)
    return plan


@pytest.fixture(scope="module")
def records(plan):
    return list(plan.records(1, plan.total_records))


def test_earlier_releases_unchanged():
    for name, digest in FROZEN.items():
        assert sha256((RELEASES / name).read_bytes()).hexdigest() == digest, name


def test_v5_holds_every_v4_payload(catalog):
    v4 = json.loads((RELEASES / "v4/catalog.json").read_bytes())
    release = catalog["dataset_v1_release"]
    assert release["base_catalog_sha256"] == v4["catalog_sha256"]
    assert catalog["cases"][: len(v4["cases"])] == v4["cases"]
    assert release["base_case_count"] == len(v4["cases"])
    for key, value in v4["geometry_by_layout_id"].items():
        assert catalog["geometry_by_layout_id"][key] == value
    for key, value in v4["complexity_by_case_id"].items():
        assert catalog["complexity_by_case_id"][key] == value
    for key in ("profile", "world_diversity", "world_diversity_v2", "layout_diversity", "complexity", "env_quantities"):
        assert catalog[key] == v4[key], key
    added = catalog["cases"][len(v4["cases"]):]
    assert sorted(c["case_id"] for c in added) == release["replacement_case_ids"]
    assert not release_blockers(catalog)


def test_excluded_cases_have_reasons_zero_families_and_replacements(catalog, plan):
    release = catalog["dataset_v1_release"]
    excluded = release["excluded_cases"]
    assert set(excluded) == set(release["native_reset"]["failed_cases"])
    families = Counter(f.case_id for f in plan.allocation.families)
    by_id = {c["case_id"]: c for c in catalog["cases"]}
    for cid, info in excluded.items():
        assert cid in by_id and families[cid] == 0 and info["families"] == 0
        assert info["reason"] == "native_reset_failed" and info["errors"]
        for rid in info["replacement_case_ids"]:
            assert rid in release["replacement_case_ids"]
            new = by_id[rid]
            assert [new["scenario_card_id"], new["width_nominal_m"]] == info["cell"][:2]
    assert families[ND_COUNTEREXAMPLE] == 0
    assert set(release["native_reset"]["record_sha256_by_case"]) == set(by_id)


def test_every_p1_v8_record_runs_the_articulated_profile(catalog, plan, records):
    pin = catalog["dataset_v1_release"]["collection_runtime"]
    assert plan.generator_version == "p1-v8" and len(records) == 24_000
    header = plan.header(24_000)
    assert header["collection_runtime"] == pin and header["catalog_release"]["path"] == "data/catalogs/p1/v5/catalog.json"
    modes, visuals = Counter(), Counter()
    for record in records:
        sim = record["resolved_runtime_config"]["simulation"]
        modes[sim.get("human_collider_mode", "fixed_cylinder")] += 1
        visuals[sim.get("human_visuals")] += 1
        assert record["generator_version"] == "p1-v8"
        assert sim["human_body_twist_mode"] == "none"
        check_collection_runtime(record, pin)
    assert modes == {"articulated": 24_000} and modes["fixed_cylinder"] == 0
    assert visuals == {"quaternius": 24_000}


def test_every_p1_v8_record_ends_episodes_with_the_p5_goal_test(plan, records):
    """Q1 (2026-12-09): runtime and P5 use one goal threshold, read from the P5 protocol."""
    p5 = load_p5_protocol_config(ROOT / "configs/evaluation/p5_protocol_v1.yaml")
    pin = goal_termination_pin(ROOT)
    assert plan.header(24_000)["goal_termination"] == pin
    assert pin["goal_tolerance_m"] == p5.goal_tolerance_m == 0.33154018 and pin["goal_comparison"] == "le"
    for record in records:
        experiments = record["resolved_runtime_config"]["experiments"]
        assert experiments["goal_tolerance_m"] == p5.goal_tolerance_m
        assert experiments["goal_strict_inequality"] is False
        check_goal_termination(record["resolved_runtime_config"], p5)
    stale = deepcopy(records[0]["resolved_runtime_config"])
    stale["experiments"]["goal_tolerance_m"] = 0.1
    with pytest.raises(ValueError, match="P5 protocol"):
        check_goal_termination(stale, p5)


def test_p1_v8_keeps_the_p1_v7_families_splits_and_seeds(catalog, plan, records):
    legacy = StratifiedMasterPlan(catalog, catalog["dataset_v1_release"]["split_config"], collection_generator="p1-v7")
    freeze = json.loads((ROOT / "configs/dataset/dataset_v1_freeze.json").read_bytes())
    assert legacy.plan_id == plan.allocation_id == freeze["plan"]["allocation_id"]
    assert plan.plan_id != legacy.plan_id and plan.header(24_000)["allocation"]["generator_version"] == "p1-v7"
    changed = Counter()
    for index in range(1, 24_001, 97):
        old, new = legacy.record(index), records[index - 1]
        assert old["resolved_runtime_config"]["experiments"]["goal_tolerance_m"] == 0.1
        for key in sorted(set(old) | set(new)):
            if old.get(key) != new.get(key):
                changed[key] += 1
        old_runtime, new_runtime = deepcopy(old["resolved_runtime_config"]), deepcopy(new["resolved_runtime_config"])
        for runtime in (old_runtime, new_runtime):
            runtime["experiments"].pop("goal_tolerance_m")
            runtime["experiments"].pop("goal_strict_inequality", None)
        assert old_runtime == new_runtime
    assert set(changed) == {"generator_version", "config_sha256", "execution_key", "resolved_runtime_config"}


def test_milestone_batches_match_the_freeze_record(catalog, plan):
    """Researcher 2026-12-10: 18 shared batches, any collector; every family once."""
    from types import SimpleNamespace

    freeze = json.loads((ROOT / "configs/dataset/dataset_v1_freeze.json").read_bytes())
    path = ROOT / freeze["assignment"]["path"]
    assert sha256(path.read_bytes()).hexdigest() == freeze["assignment"]["file_sha256"]
    sealed = json.loads(path.read_bytes())
    families = [SimpleNamespace(index=i + 1, split=f.split, family_id=f.family_id)
                for i, f in enumerate(plan.allocation.families)]
    fake = SimpleNamespace(families=families, header=plan.header(24_000), scope={
        "plan_id": plan.plan_id, "plan_sha256": freeze["plan"]["snapshot_sha256"], "catalog_sha256": plan.catalog_sha256})
    assert build_assignment(fake, load_assignment_config(ROOT / freeze["assignment"]["config"])) == sealed
    ranges = {b["batch"]: b["ranges"] for b in sealed["batches"]}
    assert [n for n in ranges if n.startswith("eval")] == [f"eval_b{i:02d}" for i in range(1, 6)]
    assert [n for n in ranges if n.startswith("train")] == [f"train_b{i:02d}" for i in range(1, 14)]
    assert ranges["eval_b01"] == [[1, 400]] and ranges["train_b01"] == [[2001, 2400]] and ranges["train_b13"] == [[6801, 7000]]
    covered = [i for b in sealed["batches"] for f, l in b["ranges"] for i in range(f, l + 1)]
    assert sorted(covered) == list(range(1, 7001)) and len(covered) == len(set(covered)) == 7_000
    assert all(b["families"] <= 400 for b in sealed["batches"])
    assert [f.split for f in families[2000:7000]] == ["train"] * 5000


def test_p1_v7_splits_caps_and_nested_prefixes(catalog, plan, records):
    alloc = plan.allocation
    assert Counter(f.split for f in alloc.families) == {"train": 10_000, "val_id": 500, "test_id": 500, "test_ood": 1_000}
    nc = sum(f.stratum.cooperation_class == "NC" for f in alloc.families) / 12_000
    assert 0.19 <= nc <= 0.21 and nc == catalog["dataset_v1_release"]["nc_fraction"]
    by_id = plan.cases_by_id
    train = defaultdict(Counter)
    for f in alloc.families:
        card = by_id[f.case_id]["scenario_card_id"]
        if card == "IN":
            assert f.split == "test_ood" and f.ood_axis == "scenario_card"
        if f.stratum.backend == "sfm_jupedsim":
            assert f.split == "test_ood" and f.ood_axis == "backend"
        if f.split == "train":
            train[card][by_id[f.case_id]["geometry_sha256"]] += 1
    for card, counts in train.items():
        assert max(counts.values()) <= 40 and sum(counts.values()) / len(counts) <= 12, card
    assert "IN" not in train
    assert check_split_isolation(records, plan.split_config)["verified"]
    nested = nested_train_subsets(alloc, set())
    assert nested[2_000] == nested[5_000][:2_000] == nested[10_000][:2_000]
    assert nested[5_000] == nested[10_000][:5_000]
    for part, families in alloc.by_part.items():
        expected = [f for f in families if not f.is_reserve]
        assert select_release(families, alloc.designs[part], len(expected), set()) == expected


def test_prepare_episode_checks_the_pinned_human_assets(catalog, records):
    record = next(r for r in records if r["human_init_state"]["people_count"] >= 2)
    config = prepare_episode(record, catalog, repo=ROOT)
    assert config.simulation.human_collider_mode == "articulated"
    tampered = deepcopy(catalog)
    assets = tampered["dataset_v1_release"]["collection_runtime"]["human_asset_sources_sha256"]
    assets["assets/humans/casual_female/clips/walk"] = "0" * 64
    with pytest.raises(ValueError, match="human assets"):
        prepare_episode(record, tampered, repo=ROOT)


def test_release_blockers_require_native_reset_evidence(catalog):
    broken = deepcopy(catalog)
    broken["dataset_v1_release"]["native_reset"]["record_sha256_by_case"].pop(catalog["cases"][0]["case_id"])
    assert any("native reset evidence" in b for b in release_blockers(broken))


def test_freeze_record_matches_catalog_profile_and_plan(catalog, plan):
    freeze = json.loads((ROOT / "configs/dataset/dataset_v1_freeze.json").read_bytes())
    for key in ("file_sha256", "manifest_sha256"):
        path = freeze["catalog"]["path" if key == "file_sha256" else "manifest_path"]
        assert sha256((ROOT / path).read_bytes()).hexdigest() == freeze["catalog"][key]
    assert freeze["catalog"]["catalog_sha256"] == catalog["catalog_sha256"]
    assert freeze["plan"]["plan_id"] == plan.plan_id and freeze["plan"]["generator_version"] == "p1-v8"
    assert freeze["plan"]["goal_termination"] == goal_termination_pin(ROOT)
    assert freeze["plan"]["record_count"] == plan.total_records == 24_000
    profile = freeze["collider_profile"]
    assert sha256((ROOT / profile["path"]).read_bytes()).hexdigest() == profile["file_sha256"]
    pin = catalog["dataset_v1_release"]["collection_runtime"]
    assert profile["profile_sha256"] == pin["human_articulation_profile"]["profile_sha256"]
    assert profile["clip_sha256"] == pin["human_articulation_profile"]["clip_sha256"]
    assert profile["human_collider_mode"] == "articulated"
    assert freeze["d13b"] == catalog["dataset_v1_release"]["d13b"]
    gates = freeze["gates"]
    assert gates["native_reset_cases"]["failed_cases"] == [] and gates["native_reset_families"]["failed_families"] == []
    assert gates["native_reset_families"]["families"] == 12_000
    assert gates["native_reset_families"]["plan_id"] == plan.plan_id
    assert gates["native_reset_cases"]["sources_key"] == gates["native_reset_families"]["sources_key"]
