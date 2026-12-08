"""D-WORLD acceptance and regression tests for qualified geometry and split allocation."""

import json
import os
from collections import Counter
from hashlib import sha256
from math import dist
from pathlib import Path

import pytest
from shapely.geometry import LineString

from narrow_nav.dataset.catalog_release import verify_catalog_release
from narrow_nav.dataset.layout_diversity import ND_COUNTEREXAMPLE
from narrow_nav.dataset.master_plan import StratifiedMasterPlan, canonical_json
from narrow_nav.dataset.splits import (
    check_split_isolation,
    load_split_qa_config,
    nested_train_subsets,
)
from narrow_nav.dataset.world_diversity import (
    check_endpoint_spacing,
    corridor_world,
    open_space_world,
)
from narrow_nav.dataset.world_novelty import WorldNovelty
from scripts.dataset.world_diversity import _context
from scripts.diagnostics.d_env_dryrun import stratified_subset

ROOT = Path(__file__).resolve().parents[2]
RELEASES = ROOT / "data/catalogs/p1"
OLD_FILES = {
    "v1/catalog.json": "92d024292aa80db530ca76510a7b69aa43e616df867187b525164e11102c05fc",
    "v1/MANIFEST.json": "b05d7b2c0ffd75c037748f0183bdd1ee2b938a9023b8ec90655214f6685793ca",
    "v2/catalog.json": "1b4348d62f4a0e5e2b5ca58e2eef0fd8bb75d8414337343f2454edc0664803c0",
    "v2/MANIFEST.json": "0894f9b841a66bb7ed97c32dffc1614876b36c80f6430773f7c1c1bd7e2045fd",
}


@pytest.fixture(scope="module")
def catalog():
    override = os.environ.get("D_WORLD_TEST_CATALOG")
    path = Path(override) if override else RELEASES / "v3/catalog.json"
    if not path.is_file():
        if override:
            pytest.fail(f"missing D-WORLD qualification preview {path}")
        pytest.skip("D-WORLD release has not passed qualification")
    if not override:
        verify_catalog_release(path, repo=ROOT)
    return json.loads(path.read_bytes())


@pytest.fixture(scope="module")
def plan(catalog):
    return StratifiedMasterPlan(catalog, load_split_qa_config(ROOT / "configs/dataset/d18_splits_qa_v4.yaml"))


def test_committed_catalogs_unchanged():
    for path, digest in OLD_FILES.items():
        assert sha256((RELEASES / path).read_bytes()).hexdigest() == digest


def test_hash_authored_parameters_and_spawn_spacing():
    rules, _, _, settings, _, env, *_ = _context()
    for card, width, subtype in (
        ("FA", 2.4, "head_on"), ("MG", 3.0, "small_group"),
        ("OT", 3.6, "pedestrian_overtaking"), ("IN", 1.2, "crossing"),
    ):
        for trial in range(16):
            a = corridor_world(card, width, subtype, trial, settings, rules)
            assert a == corridor_world(card, width, subtype, trial, settings, rules)
            assert 0.7 <= a.human_speed_mps <= 1.3
            if card != "IN":
                assert 10 <= a.parameters["length_m"] <= 18
            if card == "FA":
                assert set(a.parameters["directions"]) == {-1, 1}
    for pattern in ("OS_CIRCLE", "OS_SQUARE"):
        tested = 0
        for trial in range(15):
            from narrow_nav.dataset.open_space import Rejected

            try:
                a = open_space_world(pattern, (10, 12), trial, settings, rules, env)
            except Rejected:
                continue
            assert a == open_space_world(pattern, (10, 12), trial, settings, rules, env)
            assert 3 <= len(a.humans) <= 8
            if pattern == "OS_CIRCLE":
                radius = a.params["radius_m"]
                assert 3 <= radius <= min(5, (min(a.room_m) - 2) / 2)
                assert dist(a.robot_start[:2], a.robot_goal) == pytest.approx(2 * radius)
                for human in a.humans:
                    p, q = human["start"], human["legs"][0]["target_xy_m"]
                    assert dist(p, (-q[0], -q[1])) <= 1.0
            else:
                robot_path = LineString([a.robot_start[:2], a.robot_goal])
                midpoint = robot_path.interpolate(0.5, normalized=True)
                crossings = [
                    LineString([h["start"], h["legs"][0]["target_xy_m"]]).intersection(robot_path)
                    for h in a.humans
                ]
                assert sum(not p.is_empty and p.distance(midpoint) <= 1.5 for p in crossings) >= 2
            tested += 1
        assert tested > 0



@pytest.mark.parametrize("width", [0.9, 1.7, 2.1])
def test_d_world_intersection_compiles_without_routing_slivers(width):
    pytest.importorskip("mujoco")
    from narrow_nav.dataset.human_lanes import free_space_polygon
    from scripts.dataset.world_diversity import _candidate

    row = _candidate((("IN", width, ""), 9, "crossing", None))
    assert "case" in row
    polygon = free_space_polygon(row["geometry"]["free_space_polygon_world_m"])
    assert len(polygon.exterior.coords) == 13
    assert polygon.minimum_clearance == pytest.approx(row["case"]["width_actual_m"])


@pytest.mark.parametrize("pattern, trial", [("OS_STATIC", 1), ("OS_CLUTTER", 3)])
def test_p1_region_authored_obstacles_in_native_geometry(pattern, trial):
    pytest.importorskip("mujoco")
    from omegaconf import OmegaConf
    from shapely.geometry import box

    from narrow_nav.dataset.human_articulation_profile import apply_profile
    from narrow_nav.dataset.human_lanes import free_space_polygon
    from narrow_nav.simulation.world_builder import build_world
    from scripts.dataset.world_diversity import _candidate

    job = (("OS", 8.0, pattern), trial, "", (8.0, 10.0), "p1")
    row = _candidate(job)
    assert "case" in row, row
    assert canonical_json(row) == canonical_json(_candidate(job))
    case = row["case"]
    width = case["p1_static_clearance"]
    assert width["min_witness_width_m"] >= width["required_width_m"] - 1e-9
    tags = case["os_parameters"]["semantic_regions_by_actor"]
    assert all(zones for locations in tags.values() for zones in locations)
    polygon = free_space_polygon(row["geometry"]["free_space_polygon_world_m"])
    if pattern == "OS_STATIC":
        proxies = case["static_human_proxies"]
        assert 1 <= len(proxies) <= 4
        assert len(polygon.interiors) == len(proxies)
        assert all(p["radius_m"] == 0.25 and p["clip"] == "idle" for p in proxies)
        assert 1 <= case["people_count"] <= 3
        runtime = apply_profile(case["base_runtime_config"], _context()[4])
        scene = build_world(OmegaConf.create(runtime))
        assert {p.actor_id for p in scene.skin_actors if p.fixed} == {p["entity_id"] for p in proxies}
    else:
        assert case["people_count"] == 0
        boxes = case["corridor_geometry"]["boxes_xywh_m"]
        assert 3 <= len(boxes) <= 12
        assert all(0.4 <= w <= 0.8 and 0.4 <= h <= 0.8 for _, _, w, h in boxes)
        assert len(polygon.interiors) == len(boxes)
        assert 0.05 <= case["os_parameters"]["obstacle_area_fraction"] <= 0.25
        radius = width["required_width_m"] / 2
        buffered = [
            box(x - w / 2, y - h / 2, x + w / 2, y + h / 2).buffer(radius)
            for x, y, w, h in boxes
        ]
        assert all(
            not a.intersects(b)
            for i, a in enumerate(buffered)
            for b in buffered[i + 1:]
        )


def test_p1_semantic_groups_reserve_spawn_jitter():
    from omegaconf import OmegaConf

    from narrow_nav.dataset.human_articulation_profile import human_lane_from_wall
    from narrow_nav.dataset.world_semantics import semantic_variant

    rules, _, _, settings, profile, env, *_ = _context()
    human = OmegaConf.load(ROOT / "configs/scenarios/open_space.yaml").human_profile
    max_speed = float(human.max_speed_mps)
    lane = human_lane_from_wall(profile, max_speed_mps=max_speed, human_radius_m=float(human.radius_m))
    for pattern, trial in [("OS_DISPERSE", 0), ("OS_CONVERGE", 3), ("OS_SPLIT", 6)]:
        case = semantic_variant(pattern, (6, 8), trial, settings, rules, env, lane=lane, max_speed=max_speed)
        people = [{"id": h["id"], "initial_pose": h["start"], "goal": h["legs"][-1]["target_xy_m"]}
                  for h in case.humans]
        robot = {"id": "robot", "initial_pose": case.robot_start, "goal": case.robot_goal}
        check_endpoint_spacing(robot, people, env.hw_by_human([h["id"] for h in people]),
                               env.limits.radius_m, settings["spawn_jitter_m"])


def test_occupied_iou_counts_same_world_grid():
    def geometry(exterior):
        return {"free_space_polygon_world_m": {"exterior": exterior}}

    layouts = {
        "a": geometry([(0, 0), (0.2, 0), (0.2, 0.1), (0, 0.1)]),
        "b": geometry([(0, 0), (0.1, 0), (0.1, 0.1), (0, 0.1)]),
        "c": geometry([(0.1, 0), (0.2, 0), (0.2, 0.1), (0.1, 0.1)]),
    }
    cases = [{"scenario_card_id": "OS" if key != "c" else "IN", "layout_id": key,
              "geometry_sha256": key} for key in layouts]
    novelty = WorldNovelty({"geometry_by_layout_id": layouts}, cases, {
        "resolution_m": 0.1, "max_preferred_iou": 0.85,
    })
    assert novelty.iou("a", "a") == 1.0
    assert novelty.iou("a", "b") == pytest.approx(18 / 19)
    assert novelty.iou("b", "c") == pytest.approx(18 / 20)
    assert novelty.max_iou("a", ["OS"], {"b", "c"}) == novelty.iou("a", "b")
    assert novelty.max_iou("c", ["IN"], {"a", "b"}) is None



def test_eval_reserves_novel_geometry_before_near_duplicates():
    from narrow_nav.dataset.splits import _assign_layout_parts
    from narrow_nav.evaluation.scenario_cards import fingerprint

    class ExampleNovelty:
        threshold = 0.85

        def max_iou(self, geometry, cards, training):
            assert cards == {"FA"}
            return 0.5 if geometry in distant else 0.99

    all_geometries = [f"geometry_{i}" for i in range(5)]
    first = min(all_geometries, key=lambda g: fingerprint(("test", "train", g)))
    distant = set([g for g in all_geometries if g != first][:2])
    cases = [{"case_id": g, "geometry_sha256": g, "scenario_card_id": "FA",
              "width_nominal_m": 1.2} for g in all_geometries]
    assignments = _assign_layout_parts(
        cases, plan_id="test", held_card="IN", held_backend="sfm_jupedsim",
        id_backends=("orca",), allowed=lambda case, backend: True, novelty=ExampleNovelty(),
    )
    assert {g for g, part in assignments.items() if part in ("val_id", "test_id")} == distant

def test_v3_inherits_cases_and_qualifies_every_addition(catalog):
    by_id = {c["case_id"]: c for c in catalog["cases"]}
    assert len(by_id) == len(catalog["cases"])
    inherited = set()
    for version in ("v1", "v2"):
        old = json.loads((RELEASES / version / "catalog.json").read_bytes())
        for case in old["cases"]:
            cid = case["case_id"]
            assert canonical_json(by_id[cid]) == canonical_json(case)
            inherited.add(cid)
        for layout_id, geom in old["geometry_by_layout_id"].items():
            assert geom == catalog["geometry_by_layout_id"][layout_id]
    phases = catalog["world_diversity"]["phases"]
    replays = {cid: runs for phase in phases for cid, runs in phase["witness_replays"].items()}
    additions = by_id.keys() - inherited
    assert additions == replays.keys()
    assert {by_id[c]["world_family"] for c in additions} >= {
        "FA_WIDE", "OT_WIDE", "MG_WIDE", "IN_JUNCTION", "OS_CIRCLE", "OS_SQUARE",
    }
    for cid in additions:
        c = by_id[cid]
        assert c["literature_ref"] and c["source_family"]
        assert c["solvability"]["nominal"]["status"] == "WITNESS"
        assert c["witness_replay"]["noncooperative_ok"]
        assert replays[cid]["scripted_noncoop"]["ok"]
        assert replays[cid]["scripted_noncoop"]["guard_blocked_max"] < 250
        assert c["selection"]["mppi_screened"] is False
        for backend, run in replays[cid].items():
            if run["guard_blocked_max"] >= 250 or run["end_reason"] == "simulation_error":
                assert backend in c["backend_exclusions"]
        for kind in ("nominal", "noncooperative"):
            assert c["solvability"][kind]["witness"]["min_clearance_m"] >= catalog["profile"]["planning_margin_m"]
        actors = [
            {"id": aid, "initial_pose": actor["pose_world_m_rad"], "goal": actor["goal_world_m"]}
            for aid, actor in c["actors"].items()
        ]
        robot = next(a for a in actors if a["id"] == "robot")
        check_endpoint_spacing(
            robot, [a for a in actors if a["id"] != "robot"],
            c["env_rules"]["hw_by_human_m"], catalog["env_quantities"]["robot_action_limits"]["radius_m"],
            catalog["profile"]["spawn_jitter_m"],
        )
    assert set(catalog["complexity_by_case_id"]) == by_id.keys()
    assert set(catalog["complexity"]["thresholds"]["factors"]) == {
        "path_length_m", "humans_near_path", "min_clearance_m", "tortuosity",
    }
    if any(p["phase"] == "p1" for p in phases):
        semantic = catalog["world_diversity"]["os_semantics_by_case_id"]
        assert semantic.keys() == {cid for cid, c in by_id.items() if c["scenario_card_id"] == "OS"}
        p1_ids = next(p["witness_replays"] for p in phases if p["phase"] == "p1")
        assert {by_id[cid]["os_pattern"] for cid in p1_ids} >= {"OS_STATIC", "OS_CLUTTER"}
        assert all(semantic[cid]["authored_from_regions"] for cid in p1_ids)


def test_v5_quota_split_nesting_and_dryrun(plan):
    allocation = plan.allocation
    assert plan.generator_version == "p1-v5"
    assert plan.total_records == 24_000
    assert Counter(f.split for f in allocation.families) == {
        "train": 10_000, "val_id": 500, "test_id": 500, "test_ood": 1000,
    }
    assert 0.19 <= sum(f.stratum.cooperation_class == "NC" for f in allocation.families) / 12000 <= 0.21
    rows = []
    for f in allocation.families:
        case = plan.cases_by_id[f.case_id]
        assert case["case_id"] != ND_COUNTEREXAMPLE
        assert f.stratum.scenario_card_id == case["scenario_card_id"]
        assert f.stratum.corridor_width_m == case["width_nominal_m"]
        assert f.stratum.subtype == case.get("os_pattern", "")
        rows.append({
            "case_id": f.case_id, "geometry_sha256": case["geometry_sha256"], "split": f.split,
            "branch_family_id": f.family_id, "split_group_id": f.family_id,
            "backend": f.stratum.backend, "scenario_card_id": f.stratum.scenario_card_id,
            "split_assignment": {"ood_axis": f.ood_axis},
        })
    assert check_split_isolation(rows, plan.split_config)["verified"]
    train = nested_train_subsets(allocation, set())
    assert train[2000] == train[5000][:2000]
    assert train[5000] == train[10000][:5000]
    subset = stratified_subset(plan.catalog, plan.split_config)
    assert len(subset) == len({f.stratum for f in allocation.families}) + 60
    assert len(set(subset)) == len(subset)
    assert all(scores for scores in allocation.novelty.values())
    assert all(0 <= value <= 1 for scores in allocation.novelty.values() for value in scores.values() if value is not None)
