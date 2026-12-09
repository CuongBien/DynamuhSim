"""Collection identity, interruption recovery and immutable window revisions."""

import json
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from narrow_nav.dataset.collection_plan import (
    CollectionPlan,
    PlanFamily,
    appearance_seed,
)
from narrow_nav.dataset.collection_store import CollectionStore
from narrow_nav.dataset.episode_archive import write_json
from narrow_nav.dataset.window_index import WindowIndex
from narrow_nav.dataset.windows import WindowSpec, paired_training_rows
from narrow_nav.evaluation.scenario_cards import fingerprint
from scripts.dataset.collect import _inclusive_range, _reservation, _select, main


@pytest.fixture
def plan(tmp_path):
    catalog = {"catalog_sha256": fingerprint("catalog"), "cases": [
        {"case_id": "case0", "scenario_card_id": "FP", "geometry_sha256": fingerprint("first")},
        {"case_id": "case1", "scenario_card_id": "BC", "geometry_sha256": fingerprint("second")},
    ]}
    header = {"plan_id": fingerprint("plan"), "catalog_sha256": catalog["catalog_sha256"],
              "catalog_release": None, "record_count": 4, "family_size": 2, "train_nested_sizes": [1]}
    records = []
    for index, case in enumerate(catalog["cases"]):
        fid = fingerprint((case["case_id"], index))
        for branch in ("reference", "counterfactual"):
            records.append({
                **case, "catalog_sha256": catalog["catalog_sha256"], "logical_index": len(records) + 1,
                "branch_family_id": fid, "split_group_id": fid, "split": ["train", "test_id"][index],
                "episode_seed": index, "config_sha256": fingerprint(("runtime", index)),
                "branch": {"name": branch}, "backend": "orca", "cooperation_profile_candidate": "H1",
            })
    path = tmp_path / "plan.jsonl"
    path.write_text("\n".join(json.dumps(v) for v in [header, *records]) + "\n")
    return CollectionPlan(path, catalog, None)


def _archive(path, plan, family, *, platform="local", profile="pilot"):
    path.mkdir()
    (path / "branches").mkdir()
    runtime = {"python": "fixture"}
    write_json(path / "manifest.json", {
        **plan.scope, "branch_family_id": family.family_id, "episode_seed": family.episode_seed,
        "split": family.split, "case_id": family.case_id, "config_sha256_planned": family.config_sha256,
        "collection_profile_sha256": profile, "terminal_time_ns": 2_300_000_000,
        "platform": platform, "runtime": runtime, "runtime_sha256": fingerprint(runtime),
        "appearance_seed": appearance_seed(family.family_id),
    })
    (path / "data.txt").write_bytes(b"retained mission failure")
    return path


def test_shard_markers_resumption_corruption_and_merge(tmp_path, plan):
    source = CollectionStore(tmp_path / "source", plan)
    destination = CollectionStore(tmp_path / "destination", plan)
    family = plan.families[0]
    source.path.mkdir()
    source.state(family.family_id, "RUNNING", attempt_id=fingerprint("interrupted"))
    assert source.status(family.family_id)["state"] == "RUNNING"
    partial = source.path / "shards" / family.family_id / fingerprint("partial")
    partial.mkdir(parents=True)
    assert source.completed(family.family_id) is None
    archive = _archive(tmp_path / "first", plan, family)
    record = source.publish(archive, fingerprint("first"))
    assert source.completed(family.family_id, verify=True) == record
    assert destination.merge(source) == [family.family_id]
    assert destination.merge(source) == [family.family_id]
    sealed = destination.completed(family.family_id, verify=True)
    assert sealed["content_sha256"] == record["content_sha256"]
    snapshot = tmp_path / "snapshot.json"
    previous = destination.snapshot(snapshot)
    with pytest.raises(FileExistsError):
        destination.snapshot(snapshot)
    assert previous == json.loads(snapshot.read_bytes())
    (destination.archive(sealed) / "data.txt").write_bytes(b"corrupt")
    assert destination.status(family.family_id, verify=True)["state"] == "CORRUPTED"
    with pytest.raises(ValueError, match="previous snapshot"):
        destination.snapshot(tmp_path / "broken_extension.json", previous=snapshot)


def test_lock_platform_profile_and_conflicting_payload(tmp_path, plan):
    store = CollectionStore(tmp_path / "destination", plan)
    first, second = plan.families
    initial = _archive(tmp_path / "initial", plan, first)
    stored = store.publish(initial, fingerprint("first"))
    other_platform = _archive(tmp_path / "remote", plan, first, platform="colab")
    with pytest.raises(ValueError, match="locked to local"):
        store.publish(other_platform, fingerprint("remote"))
    different = _archive(tmp_path / "different", plan, first)
    (different / "data.txt").write_bytes(b"conflict")
    with pytest.raises(ValueError, match="conflicting duplicate"):
        store.publish(different, fingerprint("conflict"))
    assert store.completed(first.family_id, verify=True) == stored
    drift = _archive(tmp_path / "drift", plan, second, profile="drifted")
    with pytest.raises(ValueError, match="profile drift"):
        store.publish(drift, fingerprint("profile"))


def test_append_window_index_keeps_eval_fixed(tmp_path, plan):
    store = CollectionStore(tmp_path / "dataset", plan)
    train, evaluation = plan.families
    store.publish(_archive(tmp_path / "test", plan, evaluation), fingerprint("eval"))
    index = WindowIndex(tmp_path / "windows.sqlite3", store, WindowSpec())
    assert index.append_completed() == 3
    assert index.append_completed() == 0
    baseline = [row["window_id"] for row in index.rows(split="test_id", train_size=1)]
    store.publish(_archive(tmp_path / "train", plan, train), fingerprint("train"))
    assert index.append_completed() == 3
    all_rows = list(index.rows())
    assert len(all_rows) == 6 and all(row["anchor_ns"] >= 2_000_000_000 for row in all_rows)
    assert [row["window_id"] for row in index.rows(split="test_id", train_size=1)] == baseline
    assert {row["appearance_seed"] for row in all_rows} == {
        appearance_seed(train.family_id), appearance_seed(evaluation.family_id),
    }
    with pytest.raises(ValueError, match="spec"):
        WindowIndex(index.path, store, WindowSpec(proprio_dim=16)).append_completed()


def test_reservation_and_cli_incompatible_selectors(tmp_path: Path, plan):
    family = plan.families[0]
    request = {"scope": plan.scope, "platform": "local", "family_ids": [family.family_id]}
    request["reservation_sha256"] = fingerprint(request)
    path = tmp_path / "reservation.json"
    write_json(path, request)
    _reservation(path, plan, "local", [family])
    with pytest.raises(ValueError, match="outside"):
        _reservation(path, plan, "local", plan.families)
    assert _inclusive_range("1:100") == (1, 100)
    with pytest.raises(SystemExit) as exc:
        main(["collect", "--catalog", "x", "--plan", "y", "--output", "z", "--platform", "local",
              "--phase", "pilot", "--range", "1:100", "--count", "4"])
    assert exc.value.code == 2


def test_training_mixes_one_observation_and_one_branch_family():
    natural = {"split": "train", "branch_file": None}
    members = [
        {"split": "train", "family_id": "a", "anchor_ns": 2_000_000_000, "branch_file": "early.json",
         "branch_ordinal": i} for i in range(3)
    ]
    assert list(paired_training_rows([natural, *members])) == [(natural, *members)]



def test_interrupted_process_leaves_unpublished_prefix(tmp_path, plan):
    store = CollectionStore(tmp_path / "store", plan)
    family = plan.families[0]
    store.path.mkdir()
    attempt = fingerprint("killed")
    store.state(family.family_id, "RUNNING", attempt_id=attempt)
    partial = store.path / "shards" / family.family_id / attempt
    program = """
from pathlib import Path
from sys import argv
from time import sleep
path = Path(argv[1])
path.mkdir(parents=True)
(path / 'partial-sensor.bin').write_bytes(b'partial')
print('READY', flush=True)
sleep(30)
"""
    with subprocess.Popen([sys.executable, "-c", program, str(partial)], stdout=subprocess.PIPE, text=True) as child:
        assert child.stdout.readline().strip() == "READY"
        child.kill()
        assert child.wait(timeout=5) < 0
    assert store.completed(family.family_id, verify=True) is None
    failure_prefix = partial / "partial-sensor.bin"
    retry = store.publish(_archive(tmp_path / "retry", plan, family), fingerprint("retry"))
    assert store.completed(family.family_id, verify=True) == retry
    assert failure_prefix.read_bytes() == b"partial"


def test_select_ranges_and_recover_gap_in_large_plan():
    families = [
        PlanFamily(i, 2 * i - 1, 0, str(i), "train", "fixture", "runtime", i)
        for i in range(1, 10_001)
    ]
    completed = {str(i) for i in range(1, 201)} - {"157"}
    store = SimpleNamespace(
        plan=SimpleNamespace(families=families),
        completed=lambda fid, *, verify: {"family_id": fid} if fid in completed else None,
        offloaded=lambda fid: None,  # no batch of this fixture was uploaded (2026-12-09)
    )

    def select(selection=None, *, count=None, total=None):
        args = SimpleNamespace(range=selection, count=count, target_total=total, completed_from=None)
        return [family.index for family in _select(args, families, store)]

    assert select((1, 100)) == list(range(1, 101))
    assert select((101, 200)) == list(range(101, 201))
    assert select((50, 150)) == list(range(50, 151))
    assert select(count=3) == [157, 201, 202]
    assert select(total=200) == [157]
    assert select(total=199) == []
    with pytest.raises(ValueError, match="remaining"):
        select(count=10001)
