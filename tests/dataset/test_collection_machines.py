"""D19 revised (researcher 2026-12-09): machines, assignment, laptop batches and worker limits."""

import json
import shutil
from collections import namedtuple
from pathlib import Path
from types import SimpleNamespace

import pytest

from narrow_nav.dataset.collection_assignment import Assignment, build_assignment
from narrow_nav.dataset.collection_batches import (
    batch_state,
    confirm_uploaded,
    drop_merged,
    import_batch,
    pack_batch,
)
from narrow_nav.dataset.collection_plan import (
    CollectionPlan,
    appearance_seed,
    file_sha256,
)
from narrow_nav.dataset.collection_store import CollectionStore
from narrow_nav.dataset.episode_archive import write_json
from narrow_nav.evaluation.scenario_cards import fingerprint
from scripts.dataset import collect

SPLITS = ["val_id", "test_id", "train", "train", "train", "train"]


@pytest.fixture
def plan(tmp_path):
    catalog = {"catalog_sha256": fingerprint("catalog"), "cases": [
        {"case_id": f"case{i}", "scenario_card_id": "FA", "geometry_sha256": fingerprint(("geometry", i))}
        for i in range(len(SPLITS))
    ]}
    header = {"plan_id": fingerprint("plan"), "catalog_sha256": catalog["catalog_sha256"],
              "catalog_release": None, "record_count": 2 * len(SPLITS), "family_size": 2,
              "train_nested_sizes": [2, 4]}
    records = []
    for index, (case, split) in enumerate(zip(catalog["cases"], SPLITS, strict=True)):
        fid = fingerprint((case["case_id"], index))
        for branch in ("reference", "counterfactual"):
            records.append({
                **case, "catalog_sha256": catalog["catalog_sha256"], "logical_index": len(records) + 1,
                "branch_family_id": fid, "split_group_id": fid, "split": split, "episode_seed": index,
                "config_sha256": fingerprint(("runtime", index)), "branch": {"name": branch},
                "backend": "orca", "cooperation_profile_candidate": "H1",
            })
    path = tmp_path / "plan.jsonl"
    path.write_text("\n".join(json.dumps(v) for v in [header, *records]) + "\n")
    return CollectionPlan(path, catalog, None)


CONFIG = {
    "schema_version": 1, "assignment_id": "fixture", "train_size": 4, "batch_size": 2,
    "eval_machine": "laptop_a",
    "machines": {"laptop_a": {"platform": "local", "train_positions": []},
                 "colab_b": {"platform": "colab", "train_positions": [[1, 2]]},
                 "laptop_c": {"platform": "local", "train_positions": [[3, 4]]}},
}


@pytest.fixture
def assignment(plan):
    return Assignment(build_assignment(plan, CONFIG), plan)


def _archive(path, plan, family, machine, *, runtime="fixture", payload=b"episode"):
    path.mkdir(parents=True)
    (path / "branches").mkdir()
    stamp = {"python": runtime}
    write_json(path / "manifest.json", {
        **plan.scope, "branch_family_id": family.family_id, "episode_seed": family.episode_seed,
        "split": family.split, "case_id": family.case_id, "config_sha256_planned": family.config_sha256,
        "collection_profile_sha256": "production", "terminal_time_ns": 2_300_000_000,
        "platform": "colab" if machine.startswith("colab") else "local", "runtime": stamp,
        "runtime_sha256": fingerprint(stamp), "appearance_seed": appearance_seed(family.family_id),
        "machine_id": machine,
    })
    (path / "data.txt").write_bytes(payload)
    return path


def test_assignment_is_disjoint_covers_the_milestone_and_is_sealed(plan, assignment):
    machines = assignment.data["machines"]
    assert machines["laptop_a"]["ranges"] == [[1, 2]] and machines["laptop_a"]["evaluation"]
    assert machines["colab_b"]["ranges"] == [[3, 4]] and machines["laptop_c"]["ranges"] == [[5, 6]]
    assert [b["batch"] for b in machines["laptop_c"]["batches"]] == ["laptop_c_b001"]
    assert assignment.machine_of(1) == "laptop_a" and assignment.machine_of(6) == "laptop_c"
    overlap = json.loads(json.dumps(CONFIG))
    overlap["machines"]["laptop_c"]["train_positions"] = [[2, 4]]
    with pytest.raises(ValueError, match="assigned to both"):
        build_assignment(plan, overlap)
    gap = json.loads(json.dumps(CONFIG))
    gap["machines"]["laptop_c"]["train_positions"] = [[3, 3]]
    with pytest.raises(ValueError, match="exactly"):
        build_assignment(plan, gap)
    tampered = json.loads(json.dumps(assignment.data))
    tampered["machines"]["laptop_c"]["ranges"] = [[4, 6]]
    with pytest.raises(ValueError, match="sealed"):
        Assignment(tampered, plan)
    with pytest.raises(ValueError, match="not assigned to colab_b"):
        assignment.check("colab_b", "colab", plan.families[4:])
    with pytest.raises(ValueError, match="local machine"):
        assignment.check("laptop_c", "colab", plan.families[4:])


def test_store_takes_train_from_several_machines_and_refuses_duplicates(tmp_path, plan, assignment):
    store = CollectionStore(tmp_path / "drive", plan)
    store.pin_assignment(assignment)
    colab, laptop = plan.families[2], plan.families[4]  # both train, two platforms
    store.publish(_archive(tmp_path / "a", plan, colab, "colab_b"), fingerprint("a"))
    store.publish(_archive(tmp_path / "b", plan, laptop, "laptop_c"), fingerprint("b"))
    assert store.status(colab.family_id)["state"] == store.status(laptop.family_id)["state"] == "COMPLETED"
    with pytest.raises(ValueError, match="assigned to colab_b, not laptop_c"):
        store.publish(_archive(tmp_path / "c", plan, colab, "laptop_c"), fingerprint("c"))
    with pytest.raises(ValueError, match="conflicting duplicate"):
        store.publish(_archive(tmp_path / "d", plan, colab, "colab_b", payload=b"other"), fingerprint("d"))
    with pytest.raises(ValueError, match="runtime fingerprint drift"):
        store.publish(_archive(tmp_path / "e", plan, plan.families[3], "colab_b", runtime="other"), fingerprint("e"))
    other = Assignment(build_assignment(plan, {**CONFIG, "assignment_id": "other"}), plan)
    with pytest.raises(ValueError, match="another assignment"):
        store.pin_assignment(other)


def test_pack_confirm_upload_and_import(tmp_path, plan, assignment):
    laptop = CollectionStore(tmp_path / "laptop", plan)
    laptop.pin_assignment(assignment)
    batch = "laptop_c_b001"
    first, second = plan.families[4], plan.families[5]
    laptop.publish(_archive(tmp_path / "x", plan, first, "laptop_c"), fingerprint("x"))
    outbox = tmp_path / "outbox"
    with pytest.raises(ValueError, match="PENDING"):
        pack_batch(laptop, assignment, batch, outbox)
    laptop.publish(_archive(tmp_path / "y", plan, second, "laptop_c"), fingerprint("y"))
    packed = pack_batch(laptop, assignment, batch, outbox)
    tar = outbox / f"{batch}.tar"
    assert packed["state"] == "PACKED" and file_sha256(tar) == packed["tar_sha256"]
    assert (outbox / f"{batch}.tar.sha256").read_text().split() == [packed["tar_sha256"], tar.name]
    assert pack_batch(laptop, assignment, batch, outbox) == packed
    # The researcher uploads the tar; Colab imports it into the shared Drive store.
    uploads = tmp_path / "uploads"
    uploads.mkdir()
    shutil.copy(tar, uploads)
    shutil.copy(outbox / f"{batch}.tar.sha256", uploads)
    drive = CollectionStore(tmp_path / "drive", plan)
    assert import_batch(drive, uploads / tar.name, assignment=assignment)["merged"] == 2
    assert import_batch(drive, uploads / tar.name, assignment=assignment)["merged"] == 2  # idempotent
    with pytest.raises(ValueError, match="differs from the packed tar"):
        confirm_uploaded(laptop, batch, outbox, sha256="0" * 64)
    assert laptop.status(first.family_id)["state"] == "COMPLETED"
    record = confirm_uploaded(laptop, batch, outbox, sha256=packed["tar_sha256"], drive_copy=uploads / tar.name)
    assert record["state"] == "CONFIRMED" and record["drive_copy_verified"]
    assert not tar.exists() and not (laptop.path / "shards" / first.family_id).exists()
    assert laptop.status(first.family_id)["state"] == "OFFLOADED"
    assert batch_state(laptop, batch)["state"] == "CONFIRMED"
    # A restart never collects an offloaded family again.
    args = SimpleNamespace(range=(5, 6), count=None, target_total=None, completed_from=None)
    assert collect._select(args, plan.families, laptop) == []
    assert collect._status(SimpleNamespace(range=(5, 6), deep=False), laptop, plan.families, verify=True)[
        "offloaded"] == [5, 6]


def test_verify_range_reads_only_the_batch(tmp_path, plan, assignment):
    store = CollectionStore(tmp_path / "drive", plan)
    store.pin_assignment(assignment)
    store.publish(_archive(tmp_path / "a", plan, plan.families[2], "colab_b"), fingerprint("a"))
    sealed = store.completed(plan.families[2].family_id)
    (store.archive(sealed) / "data.txt").write_bytes(b"corrupt")
    outside = collect._status(SimpleNamespace(range=(5, 6), deep=False), store, plan.families, verify=True)
    assert outside["states"] == {"PENDING": 2} and not outside["issues"]
    inside = collect._status(SimpleNamespace(range=(3, 3), deep=False), store, plan.families, verify=True)
    assert inside["issues"][3]["state"] == "CORRUPTED"


def test_worker_limits_and_production_needs_a_machine(plan):
    Args = namedtuple("Args", "platform workers phase machine assignment reservation")
    with pytest.raises(ValueError, match="1-11 workers"):
        collect._collect(Args("colab", 12, "pilot", None, None, None), plan, None, [])
    with pytest.raises(ValueError, match="--machine and --assignment"):
        collect._collect(Args("local", 12, "production", None, None, None), plan, None, [])
    assert collect.MAX_WORKERS == {"local": 12, "colab": 11}
    with pytest.raises(SystemExit):
        collect.main(["collect", "--catalog", "x", "--plan", "y", "--output", "z", "--platform", "local",
                      "--phase", "pilot", "--range", "1:2", "--workers", "13"])


def test_disk_below_threshold_pauses_with_a_message(tmp_path, monkeypatch, capsys):
    free = iter([5, 5, 30])
    usage = namedtuple("usage", "total used free")
    monkeypatch.setattr(collect.shutil, "disk_usage", lambda _: usage(0, 0, next(free) * 1024**3))
    monkeypatch.setattr(collect.time, "sleep", lambda _: None)
    collect._wait_for_disk(tmp_path, 20)
    message = json.loads(capsys.readouterr().err.splitlines()[0])
    assert message["state"] == "PAUSED_DISK" and "confirm-uploaded" in message["message"]


def test_preflight_bootstrap_and_notebook_share_the_project_shapely_pin():
    root = Path(__file__).resolve().parents[2]
    pyproject = (root / "pyproject.toml").read_text()
    assert 'shapely==2.2.0' in pyproject
    assert '"shapely": "2.2.0"' in (root / "scripts/diagnostics/preflight_dataset_runtime.py").read_text()
    assert "NARROW_NAV_SHAPELY_VERSION:-2.2.0" in (root / "scripts/colab/setup_runtime.sh").read_text()
    notebook = (root / "scripts/colab/production_collection.ipynb").read_text()
    assert 'NARROW_NAV_SHAPELY_VERSION=\\"2.2.0\\"' in notebook and "2.1.2" not in notebook


def test_drop_merged_frees_local_disk_only_for_families_verified_on_drive(tmp_path, plan, assignment):
    """Colab: a local shard goes only after the Drive store holds the same content, re-hashed."""
    local = CollectionStore(tmp_path / "local", plan)
    drive = CollectionStore(tmp_path / "drive", plan)
    merged, pending, broken = plan.families[2], plan.families[3], plan.families[4]
    for family, machine, name in ((merged, "colab_b", "m"), (pending, "colab_b", "p"), (broken, "laptop_c", "b")):
        local.publish(_archive(tmp_path / name, plan, family, machine), fingerprint(name))
    drive.merge(local, index_range=(3, 3))
    drive.merge(local, index_range=(5, 5))
    sealed = drive.completed(broken.family_id)
    (drive.archive(sealed) / "data.txt").write_bytes(b"truncated upload")
    result = drop_merged(drive, local, (1, 6))
    assert result == {"dropped": [3], "kept_not_on_durable": [4, 5]}  # 4 absent, 5 corrupt on Drive
    assert local.status(merged.family_id)["state"] == "OFFLOADED"
    assert not (local.path / "shards" / merged.family_id).exists()
    assert local.status(pending.family_id)["state"] == "COMPLETED"  # not on Drive yet: kept
    assert local.status(broken.family_id)["state"] == "COMPLETED"  # Drive copy corrupt: kept
    assert drop_merged(drive, local, (1, 6))["dropped"] == []
    args = SimpleNamespace(range=(3, 4), count=None, target_total=None, completed_from=None)
    assert [f.index for f in collect._select(args, plan.families, local)] == [4]
