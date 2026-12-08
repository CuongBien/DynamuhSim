"""Assemble and audit the D-WORLD release from complete qualification journals."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from narrow_nav.dataset.catalog_release import (
    verify_catalog_release,
    write_catalog_release,
)
from narrow_nav.dataset.complexity import assign, case_factors
from narrow_nav.dataset.cooperation import NONCOOPERATIVE_ENGINE as NC
from narrow_nav.dataset.env_rules import validate_catalog_env_rules
from narrow_nav.dataset.human_lanes import (
    free_space_polygon,
    validate_catalog_human_lanes,
)
from narrow_nav.dataset.qualification_records import GUARD_LIMIT_SUBSTEPS
from narrow_nav.dataset.world_semantics import historic_semantic_annotations
from narrow_nav.evaluation.scenario_cards import fingerprint
from scripts.dataset.world_diversity import (
    ROOT,
    RULES,
    SPLIT,
    _context,
    _git,
    check_qualified_endpoint_spacing,
)

DIRECTION = {"path_length_m": 1, "humans_near_path": 1, "min_clearance_m": -1, "tortuosity": 1}


def assemble(inputs):
    rules, source, base, settings, _, env, *_ = _context()
    verify_catalog_release(source, repo=ROOT)
    sources = {}
    seen = {c["case_id"] for c in base["cases"]}
    geometry_hashes = {g["geometry_sha256"] for g in base["geometry_by_layout_id"].values()}
    geometry = dict(base["geometry_by_layout_id"])
    cases = list(base["cases"])
    phases = []
    excluded_pairs = list(base["excluded_pairs"])
    packages = inputs[0]["validation_packages"]
    phase_names = [item["evidence"]["phase"] for item in inputs]
    if phase_names not in (["p0"], ["p0", "p1"]):
        raise ValueError("qualification phases must be supplied in P0, P1 order")
    if len(inputs) == 2 and inputs[1]["evidence"]["p0_qualification_sha256"] != fingerprint(inputs[0]):
        raise ValueError("P1 was qualified against a different P0 journal")
    for item in inputs:
        evidence = item["evidence"]
        if item["partial"] or evidence["base_catalog_sha256"] != base["catalog_sha256"]:
            raise ValueError("release requires complete qualification against the pinned base")
        if item["validation_packages"] != packages:
            raise ValueError("qualification journals have different package versions")
        sources.update(item["source_sha256"])
        phases.append({**evidence, "source_sha256": item["source_sha256"]})
        excluded_pairs.extend(evidence["excluded_pairs"])
        geometry.update(item["geometry_by_layout_id"])
        for case in item["cases"]:
            cid, geom = case["case_id"], case["geometry_sha256"]
            check_qualified_endpoint_spacing(case, env.limits.radius_m, settings["spawn_jitter_m"])
            if cid in seen or geom in geometry_hashes:
                raise ValueError(f"qualified case {cid} duplicates a case ID or geometry")
            runs = evidence["witness_replays"][cid]
            if set(runs) != {*settings["backends"], NC}:
                raise ValueError(f"incomplete replay evidence for {cid}")
            control = runs[NC]
            if (not case["solvability"]["noncooperative_allowed"] or not control["ok"]
                    or control["guard_blocked_max"] >= GUARD_LIMIT_SUBSTEPS
                    or case["witness_replay"]["record_sha256"] != fingerprint(runs)):
                raise ValueError(f"unqualified NC replay for {cid}")
            seen.add(cid)
            geometry_hashes.add(geom)
            cases.append(case)

    factors = {}
    for case in cases:
        polygon = free_space_polygon(geometry[case["layout_id"]]["free_space_polygon_world_m"])
        factors[case["case_id"]] = case_factors(case, polygon, env, settings, witness_factors=True)
    tags = [{"case_id": case["case_id"]} for case in cases]
    definitions = {
        "path_length_m": "E0 static shortest feasible robot centre path, metres.",
        "humans_near_path": "Nominal closest approach within 3 m at the same time, count.",
        "min_clearance_m": "Twice the smallest distance to the static boundary along the nominal witness, metres. Witness sampled every 0.01 s and joined.",
        "tortuosity": "Static shortest feasible path length divided by straight start-to-goal distance.",
        "literature_ref": "https://arxiv.org/abs/2008.13315",
    }
    complexity = assign(tags, factors, {"version": "complexity_v2"}, direction=DIRECTION, definitions=definitions)
    provenance = {
        **base["provenance"], "git_commit": _git("rev-parse", "HEAD"),
        "git_dirty": bool(_git("status", "--porcelain")), "source_sha256": sources,
        "validation_packages": packages,
    }
    out = {
        **base, "provenance": provenance, "cases": cases, "geometry_by_layout_id": geometry,
        "complexity": complexity, "complexity_by_case_id": {t["case_id"]: t["complexity"] for t in tags},
        "excluded_pairs": excluded_pairs,
        "world_diversity": {
            "schema_version": 1, "rules_path": RULES, "split_config_path": SPLIT,
            "base_catalog": rules["base_catalog"], "base_catalog_sha256": base["catalog_sha256"],
            "geometry_count": len(geometry_hashes), "phases": phases,
            "os_semantics_by_case_id": {
                case["case_id"]: historic_semantic_annotations(case)
                for case in cases if case["scenario_card_id"] == "OS"
            },
        },
    }
    out.pop("catalog_sha256")
    out["catalog_sha256"] = fingerprint(out)
    validate_catalog_human_lanes(out)
    validate_catalog_env_rules(out)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qualified", type=Path, nargs="+", required=True)
    output = parser.add_mutually_exclusive_group(required=True)
    output.add_argument("--release-dir", type=Path)
    output.add_argument("--preview", type=Path)
    args = parser.parse_args(argv)
    if args.release_dir and _git("status", "--porcelain"):
        parser.error("commit the generator and tests before releasing from a clean tree")
    inputs = [json.loads(path.read_text()) for path in args.qualified]
    if args.release_dir and [item["evidence"]["phase"] for item in inputs] != ["p0", "p1"]:
        parser.error("release requires both completed phases")
    catalog = assemble(inputs)
    if args.preview:
        from scripts.dataset.layout_diversity import _atomic_write

        _atomic_write(args.preview, catalog)
    else:
        from narrow_nav.dataset.master_plan import StratifiedMasterPlan
        from narrow_nav.dataset.splits import load_split_qa_config

        StratifiedMasterPlan(catalog, load_split_qa_config(ROOT / SPLIT))
        manifest = write_catalog_release(
            catalog, args.release_dir.resolve(), repo=ROOT,
            command=" ".join(["python -m scripts.dataset.world_release", *(sys.argv[1:] if argv is None else argv)]),
        )
        print(json.dumps(manifest["git"], sort_keys=True))
    print(json.dumps({"cases": len(catalog["cases"]), "geometry": catalog["world_diversity"]["geometry_count"],
                      "catalog_sha256": catalog["catalog_sha256"]}, sort_keys=True))


if __name__ == "__main__":
    main()
