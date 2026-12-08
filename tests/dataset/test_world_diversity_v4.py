"""Acceptance gates for the p1/v4 catalog and its bounded p1-v6 plan."""

import json
import os
from collections import Counter, defaultdict
from dataclasses import replace
from hashlib import sha256
from itertools import combinations
from math import dist
from pathlib import Path

import pytest
from shapely.geometry import LineString, box

from narrow_nav.dataset.catalog_release import verify_catalog_release
from narrow_nav.dataset.human_articulation_profile import human_lane_from_wall
from narrow_nav.dataset.human_lanes import free_space_polygon
from narrow_nav.dataset.layout_diversity import ND_COUNTEREXAMPLE
from narrow_nav.dataset.master_plan import StratifiedMasterPlan, canonical_json
from narrow_nav.dataset.splits import (
    PartDesign,
    Stratum,
    _capped_training,
    check_split_isolation,
    nested_train_subsets,
    select_release,
)
from narrow_nav.dataset.world_diversity import _actor
from narrow_nav.dataset.world_diversity_v4 import FP_SOURCES, FP_WIDTHS, corridor_v4
from narrow_nav.dataset.world_novelty import WorldNovelty
from narrow_nav.evaluation.scenario_cards import fingerprint
from scripts.dataset.world2_qualify import context
from scripts.dataset.world2_release import DIRECTION, v4_factors
from scripts.dataset.world_diversity import check_qualified_endpoint_spacing

ROOT = Path(__file__).resolve().parents[2]
RELEASES = ROOT / "data/catalogs/p1"
OLD = {
    "v1/catalog.json": "92d024292aa80db530ca76510a7b69aa43e616df867187b525164e11102c05fc",
    "v1/MANIFEST.json": "b05d7b2c0ffd75c037748f0183bdd1ee2b938a9023b8ec90655214f6685793ca",
    "v2/catalog.json": "1b4348d62f4a0e5e2b5ca58e2eef0fd8bb75d8414337343f2454edc0664803c0",
    "v2/MANIFEST.json": "0894f9b841a66bb7ed97c32dffc1614876b36c80f6430773f7c1c1bd7e2045fd",
    "v3/catalog.json": "13ee25c2bc48b7682443faf620a0864d1cef2f7abc3d5520bf6cf3ba7c46eb17",
    "v3/MANIFEST.json": "385f39837c249c16e86f268b3d0ae1b0ea605b4696389df16768b7670c003cda",
}


@pytest.fixture(scope="module")
def catalog():
    path = Path(os.environ.get("D_WORLD2_TEST_CATALOG", RELEASES / "v4/catalog.json"))
    if not path.is_file():
        pytest.fail(f"missing the required D-WORLD-2 release {path}")
    if "D_WORLD2_TEST_CATALOG" not in os.environ:
        assert verify_catalog_release(path, repo=ROOT)
    return json.loads(path.read_bytes())


@pytest.fixture(scope="module")
def plan(catalog):
    return StratifiedMasterPlan(catalog, catalog["world_diversity_v2"]["split_config"])


def test_v1_to_v3_digests_unchanged():
    for relative, digest in OLD.items():
        assert sha256((RELEASES / relative).read_bytes()).hexdigest() == digest


def test_cap_uses_geometry_identity_and_nearest_eligible_cell():
    low, mid, high = (Stratum("BC", w, "orca", "H2") for w in (1.2, 1.5, 1.9))
    counts = {low: 4, mid: 1, high: 1}
    design = PartDesign((("orca", "H2"),), (1,), tuple(("BC", w, "") for w in (1.2, 1.5, 1.9)))
    buckets = {low: ["case_a", "case_b"], mid: ["case_c"], high: ["case_d", "case_e"]}
    geometries = {"case_a": "geom_a", "case_b": "geom_a", "case_c": "geom_c", "case_d": "geom_d", "case_e": "geom_e"}
    final, picked, moves = _capped_training(design, counts, buckets, geometries, 2)
    assert final == {low: 2, mid: 2, high: 2}
    assert [move["to"]["corridor_width_m"] for move in moves] == [1.5, 1.9]
    assert {move["from"]["backend"] for move in moves} == {move["to"]["backend"] for move in moves} == {"orca"}
    assert max(Counter(geometries[c] for cases in picked.values() for c in cases).values()) == 2


def test_mg21_staggers_both_endpoints_and_retries_a_smaller_e1_roster():
    _, rules, settings, profile, env, *_ = context()
    variants = (corridor_v4("MG", 2.1, "small_group", trial, settings, rules) for trial in range(90))
    variant = next(v for v in variants if v.parameters["requested_people"] == 4)
    lane_from_wall = human_lane_from_wall(profile, max_speed_mps=1.3, human_radius_m=0.25)

    def formation(quantities):
        robot = _actor("robot", (-4.0, 0.0), (4.0, 0.0))
        return variant.adjust_roster((robot, []), 2.1, quantities, lane_from_wall)

    robot, people = formation(env)
    assert len(people) == 4
    assert (robot, people) == formation(env)
    hw = env.hw_by_human([p["id"] for p in people])
    spacing_buffer = 0.10 + 2 * settings["spawn_jitter_m"]
    for i, person in enumerate(people):
        x, y, _ = person["initial_pose"]
        gx, gy = person["goal"]
        direction = 1 if i < 2 else -1
        assert (gx - x) * direction > 0
        assert y * direction < 0 and y == gy
        assert 2.1 / 2 - abs(y) >= lane_from_wall
    for a, b in combinations(people, 2):
        for field in ("initial_pose", "goal"):
            assert dist(a[field][:2], b[field][:2]) >= hw[a["id"]] + hw[b["id"]] + spacing_buffer
    # A larger robot rules out the shared cross-section without changing the formation draw.
    _, smaller = formation(replace(env, d_robot_m=env.d_robot_m + 0.20))
    assert [p["id"] for p in smaller] == ["human_01", "human_02"]


def test_inherits_exact_payloads_and_preserves_native_gates(catalog):
    base = json.loads((RELEASES / "v3/catalog.json").read_bytes())
    by_id = {c["case_id"]: c for c in catalog["cases"]}
    assert len(by_id) == len(catalog["cases"])
    added = set(by_id)
    for c in base["cases"]:
        cid = c["case_id"]
        assert canonical_json(by_id[cid]) == canonical_json(c)
        added.remove(cid)
    for layout_id, geom in base["geometry_by_layout_id"].items():
        assert catalog["geometry_by_layout_id"][layout_id] == geom
    published = catalog["world_diversity_v2"]
    evidence = {cid: replays for phase in published["phases"] for cid, replays in phase["witness_replays"].items()}
    assert added == evidence.keys() if published["fp"]["included"] else added <= evidence.keys()
    _, _, settings, _, env, *_ = context()
    known = {c["geometry_sha256"] for c in base["cases"]}
    for cid in sorted(added):
        case = by_id[cid]
        assert case["geometry_sha256"] not in known
        known.add(case["geometry_sha256"])
        assert case["source_family"] and case["literature_ref"]
        assert not case["selection"]["mppi_screened"]
        qualification = case["solvability"]
        assert qualification["nominal"]["status"] == qualification["noncooperative"]["status"] == "WITNESS"
        replay = evidence[cid]
        assert replay["scripted_noncoop"]["ok"] and replay["scripted_noncoop"]["guard_blocked_max"] < 250
        assert fingerprint(replay) == case["witness_replay"]["record_sha256"]
        for backend, result in replay.items():
            if result["guard_blocked_max"] >= 250 or result["end_reason"] == "simulation_error":
                assert backend in case["backend_exclusions"]
        check_qualified_endpoint_spacing(case, env.limits.radius_m, settings["spawn_jitter_m"])
        if "people_count_order" in case.get("layout_parameters", {}):
            p = case["layout_parameters"]
            assert case["scenario_card_id"] == "MG" and case["width_nominal_m"] == 2.1
            assert 12 <= p["length_m"] <= 22
            assert 2 <= case["people_count"] <= p["requested_people"] <= 4
            assert case["people_count"] in p["people_count_order"]
            people = {key: value for key, value in case["actors"].items() if key != "robot"}
            hw = env.hw_by_human(sorted(people))
            for a, b in combinations(people, 2):
                minimum = hw[a] + hw[b] + 0.10 + 2 * settings["spawn_jitter_m"]
                for field in ("pose_world_m_rad", "goal_world_m"):
                    assert dist(people[a][field][:2], people[b][field][:2]) >= minimum
        if case["scenario_card_id"] in ("ND", "IN"):
            p = case["layout_parameters"]
            if case["scenario_card_id"] == "ND":
                assert 0.10 <= p["door_thickness_m"] <= 0.25
            else:
                assert 3.5 <= p["length_m"] <= 6.0
                assert 0 < p["main_route_crossing_fraction"] < 1
                x = p["intersection_center_x_m"]
                assert -0.9 <= x <= 0.9
                geom = catalog["geometry_by_layout_id"][case["layout_id"]]
                polygon = free_space_polygon(geom["free_space_polygon_world_m"])
                line = LineString([(-10, p["length_m"] * 0.8), (10, p["length_m"] * 0.8)])
                lo, _, hi, _ = polygon.intersection(line).bounds
                assert (lo + hi) / 2 == pytest.approx(x)
        if case.get("os_pattern") == "OS_CIRCLE":
            params = case["os_parameters"]
            assert params["radius_m"] == 2.0 and 3 <= case["people_count"] <= 5
            assert all(value <= 0.5 for key, value in params.items() if key.startswith("offset_"))
        if case["scenario_card_id"] == "FP":
            fp = case["floorplan"]
            assert case["source_family"] == "FP" and set(case["literature_ref"]) == set(FP_SOURCES)
            assert 1 <= case["people_count"] <= 4
            assert case["width_nominal_m"] in FP_WIDTHS
            assert 6 <= case["shortest_feasible_path_m"] <= 16
            assert 2 <= len(fp["modules_world_bounds_m"]) <= 4
            path = LineString(case["actor_route_checks"]["robot"]["static_shortest_path_xy_m"])
            assert sum(path.intersection(box(*bounds)).length > 0.01 for _, *bounds in fp["modules_world_bounds_m"]) >= 2
            assert fp["crossing_humans"]
            for human, regions in fp["human_regions_world_bounds_m"].items():
                a = case["actors"][human]
                for point, (xl, yl, xh, yh) in zip((a["pose_world_m_rad"], a["goal_world_m"]), regions, strict=True):
                    x, y = point[:2]
                    assert xl <= x <= xh and yl <= y <= yh


def test_v6_plan_training_caps_split_isolation_and_eval_iou(catalog, plan):
    alloc = plan.allocation
    assert plan.generator_version == "p1-v6" and plan.total_records == 24_000
    assert Counter(f.split for f in alloc.families) == {"train": 10_000, "val_id": 500, "test_id": 500, "test_ood": 1_000}
    assert 0.19 <= sum(f.stratum.cooperation_class == "NC" for f in alloc.families) / 12_000 <= 0.21
    rows, train, eval_ids = [], defaultdict(Counter), set()
    card_counts = defaultdict(Counter)
    for f in alloc.families:
        c = plan.cases_by_id[f.case_id]
        cid, geom, card = f.case_id, c["geometry_sha256"], c["scenario_card_id"]
        assert cid != ND_COUNTEREXAMPLE
        assert (f.stratum.scenario_card_id, f.stratum.corridor_width_m, f.stratum.subtype) == (
            card, c["width_nominal_m"], c.get("os_pattern", ""),
        )
        if card == "IN":
            assert f.split == "test_ood" and f.ood_axis == "scenario_card"
        if f.stratum.backend == "sfm_jupedsim":
            assert f.split == "test_ood" and f.ood_axis == "backend"
        if f.split == "train":
            train[card][geom] += 1
        else:
            eval_ids.add(geom)
        card_counts[f.part][card] += 1
        rows.append({"case_id": cid, "geometry_sha256": geom, "split": f.split,
                     "branch_family_id": f.family_id, "split_group_id": f.family_id,
                     "backend": f.stratum.backend, "scenario_card_id": card,
                     "split_assignment": {"ood_axis": f.ood_axis}})
    assert check_split_isolation(rows, plan.split_config)["verified"]
    per_geom = sum(train.values(), Counter())
    assert max(per_geom.values()) <= 40
    for count in train.values():
        assert max(count.values()) <= 40 and sum(count.values()) / len(count) <= 12
    for part, counts in card_counts.items():
        assert max(counts.values()) - min(counts.values()) <= 1, part
    world = catalog["world_diversity_v2"]
    assigned_eval = {plan.cases_by_id[cid]["geometry_sha256"] for cid, part in alloc.case_parts.items() if part != "train"}
    assert set(world["eval_iou_by_geometry"]) == assigned_eval
    assert {g for g, row in world["eval_iou_by_geometry"].items() if row["used_in_plan"]} == eval_ids
    index = WorldNovelty(catalog, list(plan.cases_by_id.values()), {"resolution_m": 0.1, "max_preferred_iou": 0.85})
    audited = set()
    for geometry, row in world["eval_iou_by_geometry"].items():
        assert "iou_max_train" in row
        for card, value in row["by_card"].items():
            assert (value is None and card == "IN") or (value is not None and 0 <= value <= 1)
            key = row["part"], card
            if key not in audited:
                truth = max((index.iou(geometry, g) for g in train[card]), default=None)
                assert value == truth
                audited.add(key)
    if world["fp"]["included"]:
        assert len(train["FP"]) >= 96
        for part in ("train", "val_id", "test_id", "test_ood_backend"):
            assert len(card_counts[part]) == 7 and "FP" in card_counts[part]
    else:
        assert world["fp"]["qualified"] < 60 and "FP" not in train
    for transfer in alloc.geometry_quota_transfers:
        for field in ("scenario_card_id", "backend", "cooperation_class"):
            assert transfer["from"][field] == transfer["to"][field]
    nested = nested_train_subsets(alloc, set())
    assert nested[2_000] == nested[5_000][:2_000] == nested[10_000][:2_000]
    assert nested[5_000] == nested[10_000][:5_000]
    assert nested[10_000] == [f for f in alloc.by_part["train"] if not f.is_reserve]
    for part, families in alloc.by_part.items():
        expected = [f for f in families if not f.is_reserve]
        assert select_release(families, alloc.designs[part], len(expected), set()) == expected


def test_five_complexity_factors_and_frozen_thresholds(catalog):
    tags = catalog["complexity_by_case_id"]
    assert tags.keys() == {c["case_id"] for c in catalog["cases"]}
    assert catalog["complexity"]["version"] == "complexity_v3"
    assert set(catalog["complexity"]["thresholds"]["factors"]) == DIRECTION.keys()
    _, _, settings, _, env, *_ = context()
    for card in {c["scenario_card_id"] for c in catalog["cases"]}:
        case = next(c for c in catalog["cases"] if c["scenario_card_id"] == card)
        polygon = free_space_polygon(catalog["geometry_by_layout_id"][case["layout_id"]]["free_space_polygon_world_m"])
        factors = v4_factors(case, polygon, env, settings)
        assert factors.keys() == DIRECTION.keys()
        assert tags[case["case_id"]]["factors"] == factors
        assert 0 <= factors["crossing_count"] <= case["people_count"]
        assert factors["static_obstacle_ratio"] >= 0
