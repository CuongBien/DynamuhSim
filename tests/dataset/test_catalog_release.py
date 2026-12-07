"""B4 (2026-12-06): immutable catalog releases with a pinned-input manifest and preflight."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

from narrow_nav.dataset.catalog_release import (
    verify_catalog_release,
    write_catalog_release,
)
from narrow_nav.dataset.scenarios import compile_catalog

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def release(tmp_path_factory):
    catalog = compile_catalog(ROOT, ROOT / "configs/dataset/p1_provisional.yaml")
    release_dir = tmp_path_factory.mktemp("catalogs") / "p1" / "v1"
    # A copy whose witness replay is pending (or without complexity tags) cannot be released.
    from copy import deepcopy

    from narrow_nav.dataset.catalog_release import release_blockers
    from narrow_nav.evaluation.scenario_cards import fingerprint

    pending = deepcopy(catalog)
    pending["cases"][0]["witness_replay"] = {"status": "pending"}
    del pending["cases"][1]["complexity"]
    pending["catalog_sha256"] = fingerprint({k: v for k, v in pending.items() if k != "catalog_sha256"})
    assert len(release_blockers(pending)) == 2
    with pytest.raises(ValueError, match="not ready for a release"):
        write_catalog_release(pending, release_dir, repo=ROOT, command="test")
    assert not release_dir.exists()
    # The P1 catalog carries the replay record and the complexity tags: ready.
    assert release_blockers(catalog) == []
    manifest = write_catalog_release(catalog, release_dir, repo=ROOT, command="test")
    return catalog, release_dir, manifest


def test_manifest_pins_catalog_and_inputs(release):
    catalog, release_dir, manifest = release
    assert manifest["catalog_sha256"] == catalog["catalog_sha256"]
    assert manifest["cases"] == len(catalog["cases"])
    inputs = manifest["inputs"]
    assert inputs["d13_profile"]["profile_version"] == 4
    assert set(inputs["human_backend_configs"]) == {
        "orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim", "scripted_noncoop"
    }
    assert inputs["robot_mjcf"]["path"].endswith("mecanum_robot/robot.xml")
    assert len(manifest["git"]["commit"]) == 40 and manifest["command"] == "test"
    # The dirty flag is the state before the release files were written (they live in a tmp dir
    # here; in the repository a new release directory must not make the tree dirty).
    assert isinstance(manifest["git"]["dirty"], bool)
    # 2026-12-07 PM: the complexity cut points are frozen with the release.
    assert manifest["complexity_thresholds"]["thresholds"] == catalog["complexity"]["thresholds"]
    assert set(manifest["complexity_tier_counts"]) == {"easy", "medium", "hard"}
    checked = verify_catalog_release(release_dir / "catalog.json", repo=ROOT)
    assert checked["catalog_sha256"] == catalog["catalog_sha256"]


def test_release_directory_is_immutable(release):
    catalog, release_dir, _ = release
    with pytest.raises(ValueError, match="immutable"):
        write_catalog_release(catalog, release_dir, repo=ROOT, command="again")


def test_preflight_refuses_changed_bytes_or_inputs(release, tmp_path):
    _, release_dir, manifest = release
    copy = tmp_path / "v9"
    copy.mkdir()
    (copy / "catalog.json").write_bytes((release_dir / "catalog.json").read_bytes() + b" ")
    (copy / "MANIFEST.json").write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="catalog.json bytes"):
        verify_catalog_release(copy / "catalog.json", repo=ROOT)
    (copy / "catalog.json").write_bytes((release_dir / "catalog.json").read_bytes())
    stale = json.loads(json.dumps(manifest))
    stale["inputs"]["human_backend_configs"]["csm_jupedsim"]["sha256"] = "0" * 64
    (copy / "MANIFEST.json").write_text(json.dumps(stale))
    with pytest.raises(ValueError, match="inputs changed: human_backend_configs"):
        verify_catalog_release(copy / "catalog.json", repo=ROOT)
    assert verify_catalog_release(tmp_path / "loose.json", repo=ROOT) is None


def test_plan_header_records_the_release(release, tmp_path):
    _, release_dir, manifest = release
    out = tmp_path / "plan.jsonl"
    base = [sys.executable, "-m", "scripts.dataset.plan"]
    catalog = str(release_dir / "catalog.json")
    subprocess.run(
        [*base, "build", "--catalog", catalog, "--split-config",
         "configs/dataset/d18_splits_qa_v1.yaml", "--size", "20", "--output", str(out)],
        check=True, capture_output=True, cwd=ROOT,
    )
    header = json.loads(out.read_text().splitlines()[0])
    assert header["catalog_release"]["catalog_file_sha256"] == manifest["catalog_file_sha256"]
    inspect = subprocess.run(
        [*base, "inspect", "--catalog", catalog, "--split-config",
         "configs/dataset/d18_splits_qa_v1.yaml", "--snapshot", str(out)],
        check=True, capture_output=True, cwd=ROOT, text=True,
    )
    assert json.loads(inspect.stdout)["verified_records"] == header["record_count"]
