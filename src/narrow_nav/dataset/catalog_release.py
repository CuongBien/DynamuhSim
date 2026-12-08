"""Versioned, immutable P1 catalog releases (researcher decision B4, 2026-12-06).

A release lives in ``data/catalogs/p1/v<N>/`` with ``catalog.json`` and ``MANIFEST.json``. The
manifest pins the catalog fingerprint and the SHA-256 of every input that shaped it: the D13
articulated-human profile, the P1 profile, the human backend configs and the robot MJCF. A
directory is written once; qualifying again makes ``v<N+1>``. Plans built from a release record
its path and file SHA-256, and the preflight refuses a release whose inputs changed since.
"""

from __future__ import annotations

import json
import subprocess
from hashlib import sha256
from pathlib import Path
from typing import Any

from narrow_nav.evaluation.scenario_cards import fingerprint

from .human_articulation_profile import load_profile
from .master_plan import canonical_json

MANIFEST_SCHEMA_VERSION = 1
ROBOT_MJCF = "sim/mujoco/models/robots/mecanum_robot/robot.xml"
P1_PROFILE = "configs/dataset/p1_provisional.yaml"


def _file_sha(path: Path) -> str:
    return sha256(path.read_bytes()).hexdigest()


def _git(repo: Path, *args: str) -> str:
    return subprocess.check_output(("git", "-C", str(repo), *args), text=True).strip()


def _inputs(catalog: dict[str, Any], repo: Path) -> dict[str, Any]:
    settings = catalog["profile"]
    backends = sorted(
        {*settings["backends"], *([settings["noncooperative"]["backend"]] if settings.get("noncooperative") else [])}
    )
    inputs: dict[str, Any] = {
        "p1_profile": {"path": P1_PROFILE, "sha256": _file_sha(repo / P1_PROFILE)},
        "robot_mjcf": {"path": ROBOT_MJCF, "sha256": _file_sha(repo / ROBOT_MJCF)},
        "human_backend_configs": {
            name: {
                "path": f"configs/humans/{name}.yaml",
                "sha256": _file_sha(repo / f"configs/humans/{name}.yaml"),
            }
            for name in backends
        },
    }
    profile_path = settings.get("human_articulation_profile")
    if profile_path:
        profile = load_profile(repo / profile_path, repo_root=repo)
        inputs["d13_profile"] = {
            "path": profile_path,
            "sha256": _file_sha(repo / profile_path),
            "profile_id": profile["profile_id"],
            "profile_version": profile["profile_version"],
            "profile_sha256": profile["profile_sha256"],
        }
    if diversity := catalog.get("layout_diversity"):
        for name, path in (
            ("layout_diversity", diversity["rules_path"]),
            ("base_catalog", f"{diversity['rules']['base_catalog']}/catalog.json"),
            ("base_catalog_manifest", f"{diversity['rules']['base_catalog']}/MANIFEST.json"),
        ):
            inputs[name] = {"path": path, "sha256": _file_sha(repo / path)}
    if world := catalog.get("world_diversity"):
        for name, path in (
            ("world_diversity", world["rules_path"]),
            ("world_base_catalog", f"{world['base_catalog']}/catalog.json"),
            ("world_base_manifest", f"{world['base_catalog']}/MANIFEST.json"),
            ("world_split", world["split_config_path"]),
        ):
            inputs[name] = {"path": path, "sha256": _file_sha(repo / path)}
        for phase in world.get("phases", []):
            path = phase["rules_path"]
            inputs[f"world_{phase['phase']}_rules"] = {"path": path, "sha256": _file_sha(repo / path)}
    if v4 := catalog.get("world_diversity_v2"):
        path = v4["base_catalog"]
        dirs = Path(path).parent
        for key, value in (("world2_base_catalog", path), ("world2_base_manifest", (dirs / "MANIFEST.json").as_posix())):
            inputs[key] = {"path": value, "sha256": _file_sha(repo / value)}
        if v4["split_config_sha256"] != fingerprint(v4["split_config"]):
            raise ValueError("p1-v6 split configuration fingerprint mismatch")
        inputs["world2_split"] = {"sha256": v4["split_config_sha256"]}
    if v5 := catalog.get("dataset_v1_release"):
        # INTEGRATE (2026-12-08): the v4 base, the collection runtime and its resolution code.
        path = v5["base_catalog"]
        manifest = (Path(path).parent / "MANIFEST.json").as_posix()
        for key, value in (("v1_base_catalog", path), ("v1_base_manifest", manifest),
                           ("cooperation_config", v5["collection_runtime"]["cooperation"]["path"]),
                           ("collection_runtime_code", "src/narrow_nav/dataset/collection_runtime.py"),
                           ("native_reset_code", "src/narrow_nav/dataset/native_reset.py")):
            inputs[key] = {"path": value, "sha256": _file_sha(repo / value)}
        if v5["split_config_sha256"] != fingerprint(v5["split_config"]):
            raise ValueError("p1-v7 split configuration fingerprint mismatch")
        inputs["v1_split"] = {"sha256": v5["split_config_sha256"]}
    return inputs


def release_blockers(catalog: dict[str, Any]) -> list[str]:
    """D-ENV (2026-12-07): a release needs every case's witness replayed natively (B2) and the
    complexity tags; a pending record blocks the release. (OS cases are not MPPI-screened:
    the E5 screening was dropped on 2026-12-07 PM.)"""
    if "env_quantities" not in catalog:
        return []
    out = []
    pending = sorted(c["case_id"] for c in catalog["cases"] if c.get("witness_replay", {}).get("status") != "done")
    if pending:
        out.append(f"witness replay pending for {len(pending)} cases (e.g. {pending[0]})")
    if "complexity_by_case_id" in catalog:
        tags_complete = set(catalog["complexity_by_case_id"]) == {c["case_id"] for c in catalog["cases"]}
    else:
        tags_complete = all("complexity" in c for c in catalog["cases"])
    if not catalog.get("complexity") or not tags_complete:
        out.append("complexity tags missing")
    if v5 := catalog.get("dataset_v1_release"):
        # INTEGRATE: every case has native reset evidence; a failed case is excluded, with a
        # recorded reason, 0 families and a replacement in its cell.
        reset = v5.get("native_reset", {})
        evidence = reset.get("record_sha256_by_case", {})
        ids = {c["case_id"] for c in catalog["cases"]}
        if set(evidence) != ids:
            out.append(f"native reset evidence covers {len(evidence)} of {len(ids)} cases")
        excluded = v5.get("excluded_cases", {})
        if set(reset.get("failed_cases", ())) != set(excluded):
            out.append("native reset failures and excluded cases differ")
        for cid, info in excluded.items():
            if info.get("families") != 0 or not info.get("reason") or not info.get("replacement_case_ids"):
                out.append(f"excluded case {cid} lacks a reason, 0 families or a replacement")
    return out


def write_catalog_release(
    catalog: dict[str, Any], release_dir: Path, *, repo: Path, command: str, require_ready: bool = True
) -> dict[str, Any]:
    """Write ``catalog.json`` and ``MANIFEST.json`` into a new, never-existing directory.

    ``require_ready=False`` only serves tests of the release mechanics."""
    blockers = release_blockers(catalog)
    if blockers and require_ready:
        raise ValueError("catalog is not ready for a release: " + "; ".join(blockers))
    if release_dir.exists():
        raise ValueError(f"{release_dir} exists: releases are immutable, qualify into v<N+1>")
    if catalog["catalog_sha256"] != fingerprint(
        {k: v for k, v in catalog.items() if k != "catalog_sha256"}
    ):
        raise ValueError("catalog fingerprint mismatch")
    # Git state BEFORE the release files exist: the new, still untracked release must not count
    # as a dirty tree (it did on the first v1 attempt, 2026-12-07).
    git_state = {"commit": _git(repo, "rev-parse", "HEAD"), "dirty": bool(_git(repo, "status", "--porcelain"))}
    release_dir.mkdir(parents=True)
    catalog_path = release_dir / "catalog.json"
    catalog_path.write_text(canonical_json(catalog) + "\n", encoding="utf-8")
    manifest = {
        "schema_version": MANIFEST_SCHEMA_VERSION,
        "release": (
            release_dir.relative_to(repo).as_posix()
            if release_dir.is_relative_to(repo)
            else release_dir.as_posix()
        ),
        "catalog_file": "catalog.json",
        "catalog_file_sha256": _file_sha(catalog_path),
        "catalog_sha256": catalog["catalog_sha256"],
        "cases": len(catalog["cases"]),
        "qualification": catalog["qualification"],
        # 2026-12-07 PM: the complexity cut points of this catalog, frozen with the release.
        **(
            {"complexity_thresholds": {k: catalog["complexity"][k] for k in ("version", "source", "definitions", "thresholds", "rule")},
             "complexity_tier_counts": catalog["complexity"]["tier_counts"]}
            if catalog.get("complexity")
            else {}
        ),
        "inputs": _inputs(catalog, repo),
        "git": git_state,
        "command": command,
    }
    if diversity := catalog.get("layout_diversity"):
        manifest["layout_diversity"] = {"rules": diversity["rules"], "cells": diversity["cells"],
                                        "base_catalog_sha256": diversity["base_catalog_sha256"]}
    if world := catalog.get("world_diversity"):
        manifest["world_diversity"] = {
            key: world[key] for key in ("base_catalog_sha256", "geometry_count")
        }
        manifest["world_diversity"]["phases"] = [
            {key: p[key] for key in ("phase", "cells", "journal_key")} for p in world["phases"]
        ]
    if v4 := catalog.get("world_diversity_v2"):
        manifest["world_diversity_v2"] = {
            key: v4[key] for key in ("base_catalog_sha256", "geometry_count", "split_config_sha256", "fp")
        }
        manifest["world_diversity_v2"]["phases"] = [
            {key: phase[key] for key in ("journal_key", "cells")} for phase in v4["phases"]
        ]
    if v5 := catalog.get("dataset_v1_release"):
        manifest["dataset_v1_release"] = {
            key: v5[key] for key in ("base_catalog_sha256", "replacement_case_ids", "split_config_sha256", "nc_fraction", "d13b")
        }
        manifest["dataset_v1_release"]["excluded_cases"] = {
            cid: {k: info[k] for k in ("reason", "gate", "errors", "replacement_case_ids")}
            for cid, info in v5["excluded_cases"].items()
        }
        manifest["dataset_v1_release"]["collection_runtime"] = v5["collection_runtime"]
        manifest["dataset_v1_release"]["native_reset"] = {
            k: v5["native_reset"][k] for k in ("version", "sources_key", "cases", "resets", "failed_cases")
        }
        manifest["dataset_v1_release"]["complexity_tier_counts_included"] = v5["complexity_tier_counts_included"]
    (release_dir / "MANIFEST.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return manifest


def verify_catalog_release(catalog_path: Path, *, repo: Path) -> dict[str, Any] | None:
    """Preflight for a catalog inside a release directory; ``None`` when it has no manifest.

    Refuses when the catalog file, its fingerprint, or any pinned input differs from the
    manifest (a changed profile, backend config or robot model needs a new release)."""
    manifest_path = catalog_path.parent / "MANIFEST.json"
    if not manifest_path.is_file():
        return None
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    problems = []
    if manifest.get("schema_version") != MANIFEST_SCHEMA_VERSION:
        problems.append("manifest schema")
    if catalog_path.name != manifest["catalog_file"]:
        problems.append("catalog file name")
    if _file_sha(catalog_path) != manifest["catalog_file_sha256"]:
        problems.append("catalog.json bytes")
    catalog = json.loads(catalog_path.read_text(encoding="utf-8"))
    if catalog.get("catalog_sha256") != manifest["catalog_sha256"]:
        problems.append("catalog_sha256")
    current = _inputs(catalog, repo)
    if current != manifest["inputs"]:
        changed = sorted(
            key for key in {*current, *manifest["inputs"]}
            if current.get(key) != manifest["inputs"].get(key)
        )
        problems.append("inputs changed: " + ", ".join(changed))
    if problems:
        raise ValueError(f"catalog release {manifest['release']} preflight failed: " + "; ".join(problems))
    return {
        "path": manifest["release"] + "/" + manifest["catalog_file"],
        "catalog_file_sha256": manifest["catalog_file_sha256"],
        "catalog_sha256": manifest["catalog_sha256"],
    }
