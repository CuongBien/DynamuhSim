"""Assemble the immutable dataset v1 catalog p1/v5 (INTEGRATE, 2026-12-08).

p1/v5 holds every p1/v4 case payload unchanged, appends the replacement cases qualified in
INTEGRATE, and adds one block, ``dataset_v1_release``:

* ``excluded_cases``: p1/v4 cases that failed the native reset gate. They stay in ``cases``
  (the v4 payloads are immutable), the plan gives them 0 families, and the block records the
  gate, the error and the replacement cell;
* ``collection_runtime``: the resolution every p1-v7 record stores (D13 profile, collider,
  clips, cooperation config and variant, digests of the Quaternius assets);
* ``native_reset``: the case-level evidence of every case under the current runtime sources;
* the p1-v7 split policy and its allocation results (eval IoU map, quota transfers, reuse);
* ``d13b``: the final D13-B decision of release v1.

A pending or failed gate blocks the release; thresholds are those of D-WORLD-2.
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / "data/catalogs/p1/v4/catalog.json"
RELEASE_PATH = "data/catalogs/p1/v5/catalog.json"
NC_RANGE = (0.19, 0.21)


def _rows(paths: list[Path], key: str) -> tuple[dict[str, dict], set[str]]:
    rows, keys = {}, set()
    for path in paths:
        data = json.loads(path.read_bytes())
        keys.add(data["summary"]["sources_key"])
        for row in data["rows"]:
            rows[row[key]] = row
    return rows, keys


def integrate_split_config(fp: bool) -> dict:
    from narrow_nav.dataset.splits import world2_split_config

    config = world2_split_config(ROOT, fp=fp)
    config["config_id"] = "d18_splits_qa_v6"
    config["splits"]["catalog_release"] = RELEASE_PATH
    return config


def d13b_decision() -> dict:
    ual = ROOT / "humans/assets/source/ual"
    present = ual.is_dir() and any(ual.iterdir())
    if present:
        raise ValueError("UAL assets are present: run track D13-B before the release decision")
    return {
        "status": "FINAL_DEFERRED_TO_V1_1",
        "capability_matrix": "32/48",
        "excluded_variant": {"step_slide_rotate": "requires_sidestep_clip_v1_1"},
        "decided": "2026-12-08",
        "reason": "humans/assets/source/ual/ holds no UAL package on 2026-12-08; the D13-B "
                  "acceptance gates (foot-skate p95 <= 0.15 m/s, overhang <= 0.08 m, N01b "
                  "XPASS) cannot be measured, so release v1 keeps the D13-A scope.",
    }


def assemble(reset_paths: list[Path], qualified_paths: list[Path], replacement_cells: dict) -> dict:
    from narrow_nav.dataset.catalog_release import verify_catalog_release
    from narrow_nav.dataset.collection_runtime import (
        collection_runtime_pin,
        human_asset_sources_sha256,
    )
    from narrow_nav.dataset.complexity import assign
    from narrow_nav.dataset.cooperation import NONCOOPERATIVE_ENGINE
    from narrow_nav.dataset.env_rules import validate_catalog_env_rules
    from narrow_nav.dataset.human_lanes import (
        free_space_polygon,
        validate_catalog_human_lanes,
    )
    from narrow_nav.dataset.layout_diversity import ND_COUNTEREXAMPLE, cell_key
    from narrow_nav.dataset.master_plan import DATASET_V1_RELEASE, StratifiedMasterPlan
    from narrow_nav.dataset.native_reset import RESET_GATE_VERSION
    from narrow_nav.dataset.qualification_records import GUARD_LIMIT_SUBSTEPS
    from narrow_nav.dataset.splits import SplitAllocation
    from narrow_nav.dataset.world_semantics import historic_semantic_annotations
    from narrow_nav.evaluation.scenario_cards import fingerprint
    from scripts.dataset.native_reset import sources_key
    from scripts.dataset.world2_qualify import context
    from scripts.dataset.world2_release import (
        DEFINITIONS,
        DIRECTION,
        train_reuse,
        v4_factors,
    )
    from scripts.dataset.world_diversity import _git, check_qualified_endpoint_spacing

    verify_catalog_release(BASE, repo=ROOT)
    base = json.loads(BASE.read_bytes())
    _, _, settings, _, env, *_ = context()
    catalog = deepcopy(base)
    catalog.pop("catalog_sha256")

    # Replacement cases: the D-WORLD-2 gates (E0-E2, NC replay, guard, B4) on the v3 base.
    known = {c["case_id"] for c in catalog["cases"]}
    hashes = {c["geometry_sha256"] for c in catalog["cases"]}
    additions, phases = [], []
    for path in qualified_paths:
        item = json.loads(path.read_bytes())
        if item["partial"] or item["packages"] != base["provenance"]["validation_packages"]:
            raise ValueError(f"{path}: partial qualification or a different native runtime")
        for case in item["cases"]:
            cid, digest = case["case_id"], case["geometry_sha256"]
            if cid in known or digest in hashes:
                raise ValueError(f"duplicate qualified case or geometry {cid}")
            known.add(cid)
            hashes.add(digest)
            check_qualified_endpoint_spacing(case, env.limits.radius_m, settings["spawn_jitter_m"])
            evidence = item["witness_replays"][cid]
            nc = evidence[NONCOOPERATIVE_ENGINE]
            if (set(evidence) != {*settings["backends"], NONCOOPERATIVE_ENGINE}
                    or not case["solvability"]["noncooperative_allowed"]
                    or not nc["ok"] or nc["guard_blocked_max"] >= GUARD_LIMIT_SUBSTEPS
                    or fingerprint(evidence) != case["witness_replay"]["record_sha256"]):
                raise ValueError(f"incomplete native replay evidence for {cid}")
            additions.append(case)
        catalog["geometry_by_layout_id"].update(item["geometry_by_layout_id"])
        catalog["excluded_pairs"].extend(item["excluded_pairs"])
        phases.append({k: item[k] for k in (
            "journal_key", "source_sha256", "cells", "rejected_trials", "witness_replays", "excluded_pairs", "partial",
        )})
    catalog["cases"] = [*catalog["cases"], *additions]

    # Native reset gate: every case (v4 and replacements) under the current runtime sources.
    resets, keys = _rows(reset_paths, "case_id")
    current = sources_key()
    if keys != {current}:
        raise ValueError(f"native reset evidence uses runtime sources {sorted(keys)}, current {current}")
    missing = sorted(known - set(resets))
    if missing:
        raise ValueError(f"native reset evidence missing for {len(missing)} cases (e.g. {missing[0]})")
    excluded = {}
    for case in base["cases"]:
        row = resets[case["case_id"]]
        if not row["ok"]:
            errors = {k: v.get("error") for k, v in row["runs"].items() if not v["ok"]}
            excluded[case["case_id"]] = {
                "reason": "native_reset_failed", "gate": RESET_GATE_VERSION,
                "errors": errors, "record_sha256": row["record_sha256"],
                "cell": list(cell_key(case)), "families": 0,
                "replacement_case_ids": sorted(replacement_cells.get(case["case_id"], [])),
            }
    failed_new = sorted(c["case_id"] for c in additions if not resets[c["case_id"]]["ok"])
    if failed_new:
        raise ValueError(f"replacement cases failed the native reset gate: {failed_new}")
    for cid, info in excluded.items():
        cell = tuple(info["cell"])
        if not info["replacement_case_ids"]:
            raise ValueError(f"excluded case {cid} has no replacement in cell {cell}")
        for rid in info["replacement_case_ids"]:
            new = next((c for c in additions if c["case_id"] == rid), None)
            if new is None or tuple(cell_key(new)) != cell:
                raise ValueError(f"replacement {rid} of {cid} is not a new case of cell {cell}")

    # Complexity of the replacements with the frozen p1/v4 thresholds (v4 tags unchanged).
    if additions:
        factors = {}
        for c in additions:
            polygon = free_space_polygon(catalog["geometry_by_layout_id"][c["layout_id"]]["free_space_polygon_world_m"])
            factors[c["case_id"]] = v4_factors(c, polygon, env, settings)
        tags = [{"case_id": c["case_id"]} for c in additions]
        frozen = {"version": "complexity_v3", "thresholds": base["complexity"]["thresholds"]}
        assign(tags, factors, frozen, direction=DIRECTION, definitions=DEFINITIONS)
        catalog["complexity_by_case_id"].update({t["case_id"]: t["complexity"] for t in tags})

    included = [c for c in catalog["cases"] if c["case_id"] not in excluded]
    config = integrate_split_config(base["world_diversity_v2"]["fp"]["included"])
    allocation = SplitAllocation({**catalog, "cases": included}, config, "dataset_v1_release")
    reuse = train_reuse({**catalog, "cases": included}, allocation)
    over = {k: v for k, v in reuse.items() if v["max"] > 40 or v["mean"] > 12}
    if over or sum(not f.is_reserve for f in allocation.by_part["train"]) != 10_000:
        raise ValueError(f"p1-v7 train reuse exceeds the hard gate: {over}")
    if allocation.cards_without_cells:
        raise ValueError(f"ID cards without eligible cells: {allocation.cards_without_cells}")
    families = allocation.families
    nc_fraction = sum(f.stratum.cooperation_class == "NC" for f in families) / len(families)
    if not NC_RANGE[0] <= nc_fraction <= NC_RANGE[1]:
        raise ValueError(f"p1-v7 NC fraction outside {NC_RANGE}: {nc_fraction}")
    by_id = {c["case_id"]: c for c in catalog["cases"]}
    for f in families:
        card = by_id[f.case_id]["scenario_card_id"]
        if card == "IN" and (f.split != "test_ood" or f.ood_axis != "scenario_card"):
            raise ValueError("IN families must belong only to test_ood (scenario-card axis)")
        if f.case_id == ND_COUNTEREXAMPLE or f.case_id in excluded:
            raise ValueError(f"family assigned to the excluded case {f.case_id}")
    if reuse["FP"]["geometries"] < 96:
        raise ValueError("FP misses its 96-geometry training target")

    pin = collection_runtime_pin(catalog)
    pin["human_asset_sources_sha256"] = human_asset_sources_sha256(ROOT)
    sources = dict(catalog["provenance"]["source_sha256"])
    for phase in phases:
        sources.update(phase["source_sha256"])
    catalog["provenance"] = {
        **catalog["provenance"], "git_commit": _git("rev-parse", "HEAD"),
        "git_dirty": bool(_git("status", "--porcelain")), "source_sha256": sources,
    }
    tiers = Counter(catalog["complexity_by_case_id"][c["case_id"]]["complexity_tier"] for c in included)
    catalog[DATASET_V1_RELEASE] = {
        "schema_version": 1,
        "base_catalog": str(BASE.relative_to(ROOT)),
        "base_catalog_sha256": base["catalog_sha256"],
        "base_case_count": len(base["cases"]),
        "excluded_cases": excluded,
        "replacement_case_ids": sorted(c["case_id"] for c in additions),
        "replacement_phases": phases,
        "os_semantics_by_case_id": {
            c["case_id"]: historic_semantic_annotations(c) for c in additions if c["scenario_card_id"] == "OS"
        },
        "complexity_of_replacements": "complexity_v3 with the frozen p1/v4 thresholds",
        "complexity_tier_counts_included": dict(sorted(tiers.items())),
        "collection_runtime": pin,
        "native_reset": {
            "version": RESET_GATE_VERSION, "sources_key": current,
            "cases": len(resets), "resets": sum(len(r["runs"]) for r in resets.values()),
            "failed_cases": sorted(excluded),
            "record_sha256_by_case": {cid: resets[cid]["record_sha256"] for cid in sorted(known)},
        },
        "split_config": config, "split_config_sha256": fingerprint(config),
        "eval_iou_by_geometry": allocation.eval_iou_by_geometry,
        "eval_iou_resolution_m": 0.1, "eval_iou_reference": "actual_same_card_train",
        "geometry_quota_transfers": allocation.geometry_quota_transfers,
        "train_reuse_by_card": reuse,
        "nc_fraction": nc_fraction,
        "d13b": d13b_decision(),
    }
    catalog["catalog_sha256"] = fingerprint(catalog)
    validate_catalog_human_lanes(catalog)
    validate_catalog_env_rules(catalog)
    StratifiedMasterPlan(catalog, config)
    return catalog


def main(argv=None) -> int:
    from narrow_nav.dataset.catalog_release import write_catalog_release
    from scripts.dataset.layout_diversity import _atomic_write
    from scripts.dataset.world_diversity import _git

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case-reset", type=Path, nargs="+", required=True)
    parser.add_argument("--qualified", type=Path, nargs="*", default=[])
    parser.add_argument("--replacements", type=Path,
                        help="JSON {excluded_case_id: [replacement_case_id, ...]}")
    dest = parser.add_mutually_exclusive_group(required=True)
    dest.add_argument("--preview", type=Path)
    dest.add_argument("--release-dir", type=Path)
    args = parser.parse_args(argv)
    if args.release_dir and _git("status", "--porcelain"):
        parser.error("the release must be assembled from a clean checkout")
    cells = json.loads(args.replacements.read_bytes()) if args.replacements else {}
    catalog = assemble(args.case_reset, args.qualified, cells)
    if args.preview:
        _atomic_write(args.preview, catalog)
    else:
        command = " ".join(["python -m scripts.dataset.integrate_release", *(sys.argv[1:] if argv is None else argv)])
        write_catalog_release(catalog, args.release_dir.resolve(), repo=ROOT, command=command)
    release = catalog["dataset_v1_release"]
    print(json.dumps({"cases": len(catalog["cases"]), "catalog_sha256": catalog["catalog_sha256"],
                      "excluded": sorted(release["excluded_cases"]), "replacements": release["replacement_case_ids"],
                      "nc_fraction": release["nc_fraction"]}, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
