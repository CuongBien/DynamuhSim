import json
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from itertools import islice

import pytest

from narrow_nav.core.seed import derive_seed
from narrow_nav.dataset.master_plan import MasterEpisodePlan, canonical_json
from narrow_nav.evaluation.scenario_cards import fingerprint


@pytest.fixture
def lightweight_plan():
    human = {
        "entity_id": "human_01",
        "pose_world_m_rad": [2.0, 0.0, 0.0],
        "goal_world_m": [-2.0, 0.0],
        "initial_velocity_world_mps_radps": [0.0] * 3,
        "group_id": None,
        "preferred_speed_mps": 0.8,
    }
    cases = []
    for card, aperture in zip(
        ("FA", "ND", "BC", "IN", "OT", "MG"),
        (0.9, 1.2, 1.5, 1.7, 1.9, 2.1),
        strict=True,
    ):
        cases.append(
            {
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
                    backend: {"backend": backend}
                    for backend in ("orca", "sfm", "avm", "csm")
                },
            }
        )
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
            "widths_m": [0.9, 1.2, 1.5, 1.7, 1.9, 2.1],
            "backends": ["orca", "sfm", "avm", "csm"],
        },
    }
    catalog["catalog_sha256"] = fingerprint(catalog)
    return MasterEpisodePlan(catalog)


def test_t05_seed_and_records_independent_of_worker_batch_and_order(
    lightweight_plan, monkeypatch
):
    plan = lightweight_plan
    serial = list(plan.records(1, 101))
    monkeypatch.setenv("COLAB_RELEASE_TAG", "fixture")
    monkeypatch.setenv("WORKER_ID", "worker-73")
    monkeypatch.setenv("BATCH_SIZE", "7")
    with ThreadPoolExecutor(max_workers=4) as executor:
        reverse = list(executor.map(plan.record, range(101, 0, -1)))
        shards = list(
            executor.map(
                lambda first: list(plan.records(first, min(first + 6, 101))),
                range(1, 102, 7),
            )
        )
    assert serial == reverse[::-1] == [record for shard in shards for record in shard]
    for first, second in zip(serial[::2], serial[1::2]):
        assert first["branch_family_id"] == second["branch_family_id"]
        assert first["split"] == second["split"]
        assert first["episode_seed"] == second["episode_seed"]
        assert first["seed_streams"] == second["seed_streams"]
        assert first["resolved_runtime_config"] == second["resolved_runtime_config"]
        assert first["planned_id"] != second["planned_id"]
        assert first["branch"]["schedule_id"] != second["branch"]["schedule_id"]
        assert first["seed_streams"]["spawn"]["entity.human_01"] == derive_seed(
            first["episode_seed"], "spawn", "entity.human_01"
        )
    assert serial[0]["episode_seed"] != serial[2]["episode_seed"]
    assert serial[0]["human_init_state"] != serial[2]["human_init_state"]
    serial[0]["resolved_runtime_config"].clear()
    assert plan.record(1)["resolved_runtime_config"]


def _prefix(path, size):
    with path.open("rb") as stream:
        next(stream)
        return tuple(islice(stream, size))


def test_t06_extend_verified_prefix_fixed_eval_and_custom_size(
    lightweight_plan, tmp_path
):
    plan = lightweight_plan
    a, b, c, custom = (
        tmp_path / f"plan_{size}.jsonl" for size in (100, 2000, 10000, 10003)
    )
    plan.write_snapshot(a, 100)
    plan.write_snapshot(b, 2000, previous=a)
    plan.write_snapshot(c, 10000, previous=b)
    assert _prefix(a, 100) == _prefix(b, 100) == _prefix(c, 100)
    assert _prefix(b, 2000) == _prefix(c, 2000)
    assert plan.verify_snapshot(c)["verified_records"] == 10_000
    assert _prefix(a, 24) == _prefix(c, 24)
    assert {json.loads(line)["split"] for line in _prefix(c, 24)} == {
        "validation",
        "test",
    }
    assert all(json.loads(line)["split"] == "train" for line in _prefix(c, 10001)[24:])
    assert plan.snapshot_size(10003) == 10004
    assert (
        plan.record(10003)["branch_family_id"] == plan.record(10004)["branch_family_id"]
    )
    plan.write_snapshot(custom, 41)
    assert plan.verify_snapshot(custom)["header"]["record_count"] == 42
    with pytest.raises(ValueError, match="larger whole-family"):
        plan.write_snapshot(tmp_path / "same.jsonl", 1999, previous=b)
    with pytest.raises(FileExistsError):
        plan.write_snapshot(a, 100)


def test_t07_reject_duplicate_keys_tampering_and_wrong_catalog(
    lightweight_plan, tmp_path
):
    plan = lightweight_plan
    first, second = plan.records(1, 2)
    assert first["execution_key"] != second["execution_key"]
    path = tmp_path / "tampered.jsonl"
    for update, match in (
        ({"execution_key": first["execution_key"]}, "duplicate execution key"),
        ({"split": "train"}, "differs from the frozen plan"),
    ):
        path.write_text(
            "\n".join(
                map(canonical_json, (plan.header(2), first, {**second, **update}))
            )
            + "\n"
        )
        with pytest.raises(ValueError, match=match):
            plan.verify_snapshot(path)
    malformed = deepcopy(plan.catalog)
    malformed["profile"]["master_seed"] = 8
    with pytest.raises(ValueError, match="fingerprint"):
        MasterEpisodePlan(malformed)
    malformed = {
        key: value for key, value in plan.catalog.items() if key != "catalog_sha256"
    }
    malformed = deepcopy(malformed)
    malformed["profile"]["branch_schedules"]["duplicate"] = malformed["profile"][
        "branch_schedules"
    ]["hold"]
    malformed["catalog_sha256"] = fingerprint(malformed)
    with pytest.raises(ValueError, match="distinct"):
        MasterEpisodePlan(malformed)
