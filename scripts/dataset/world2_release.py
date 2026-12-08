"""Design bounded p1-v6 allocations and assemble the immutable D-WORLD-2 release."""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter, defaultdict
from fractions import Fraction
from math import ceil
from pathlib import Path

import numpy as np
from shapely.geometry import LineString, Polygon

from narrow_nav.dataset.catalog_release import write_catalog_release
from narrow_nav.dataset.complexity import assign, case_factors, robot_nominal_track
from narrow_nav.dataset.cooperation import NONCOOPERATIVE_ENGINE
from narrow_nav.dataset.env_rules import validate_catalog_env_rules
from narrow_nav.dataset.human_lanes import (
    free_space_polygon,
    validate_catalog_human_lanes,
)
from narrow_nav.dataset.layout_diversity import ND_COUNTEREXAMPLE, cell_key
from narrow_nav.dataset.master_plan import StratifiedMasterPlan
from narrow_nav.dataset.qualification_records import GUARD_LIMIT_SUBSTEPS
from narrow_nav.dataset.solvability import TRACK_DT_S, case_problem
from narrow_nav.dataset.splits import SplitAllocation, world2_split_config
from narrow_nav.dataset.world_semantics import historic_semantic_annotations
from narrow_nav.evaluation.scenario_cards import fingerprint
from scripts.dataset.layout_diversity import _atomic_write
from scripts.dataset.world2_qualify import ATTEMPT_MULTIPLIER, BASE, ROOT, context
from scripts.dataset.world_diversity import _git, check_qualified_endpoint_spacing

DIRECTION = {
    "path_length_m": 1, "humans_near_path": 1, "min_clearance_m": -1,
    "crossing_count": 1, "static_obstacle_ratio": 1,
}
DEFINITIONS = {
    "path_length_m": "Shortest E0 feasible robot centre path, metres.",
    "humans_near_path": "Nominal simultaneous closest approach within 3 m; includes nearby static human proxies.",
    "min_clearance_m": "Twice the minimum static boundary distance along the nominal witness, metres.",
    "crossing_count": "Distinct human nominal routes intersecting the robot reference transversely and passing within 1.5 m at the same nominal time.",
    "static_obstacle_ratio": "Sum of enclosed static obstacle footprint areas divided by the walkable area.",
    "frame_id": "world",
    "literature_ref": "https://arxiv.org/abs/2008.13315",
}


def v4_factors(case, polygon, env, settings):
    previous = case_factors(case, polygon, env, settings, witness_factors=True)
    previous.pop("tortuosity")
    problem, robot_path = case_problem(case, polygon, env, mode="nominal")
    corridor = LineString(robot_path)
    crossing = 0
    if problem.humans:
        times = np.arange(len(problem.humans[0].track)) * TRACK_DT_S
        robot = robot_nominal_track(robot_path, float(settings["timeout_reference_speed_mps"]), times)
        for human in problem.humans:
            route = case["actor_route_checks"][human.entity_id]["interaction_route_xy_m"]
            if corridor.crosses(LineString(route)):
                crossing += int(np.min(np.hypot(*(robot - human.track).T)) <= 1.5 + 1e-9)
    previous.update(
        crossing_count=crossing,
        static_obstacle_ratio=sum(Polygon(hole).area for hole in polygon.interiors) / polygon.area,
    )
    return previous


def append_cases(inputs, *, preview_probes=False):
    base, _, settings, _, env, *_ = context()
    cases, geometry = list(base["cases"]), dict(base["geometry_by_layout_id"])
    known = {c["case_id"] for c in cases}
    hashes = {c["geometry_sha256"] for c in cases}
    additions, phases, pairs = [], [], list(base["excluded_pairs"])
    for item in inputs:
        if item["partial"] and not preview_probes:
            raise ValueError("qualification is partial")
        if item["base_catalog_sha256"] != base["catalog_sha256"] or item["packages"] != base["provenance"]["validation_packages"]:
            raise ValueError("qualification uses a different catalog or native runtime")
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
        geometry.update(item["geometry_by_layout_id"])
        pairs.extend(item["excluded_pairs"])
        phases.append({k: item[k] for k in (
            "journal_key", "source_sha256", "cells", "rejected_trials", "witness_replays", "excluded_pairs", "partial",
        )})
    return {**base, "cases": [*cases, *additions], "geometry_by_layout_id": geometry,
            "excluded_pairs": pairs}, additions, phases


def fp_outcome(catalog, phases, *, draft=False):
    homes = sum(c["scenario_card_id"] == "FP" for c in catalog["cases"])
    fp_cells = [r for p in phases for r in p["cells"] if r["cell"][0] == "FP"]
    attempts = sum(row["attempted"] for row in fp_cells)
    included = homes >= 60 or (draft and homes > 0 and any(p["partial"] for p in phases))
    return {"included": included, "qualified": homes, "attempted": attempts, "target": 120, "exclusion_threshold": 60}


def without_fp(catalog, fp):
    if fp["included"]:
        return catalog
    layouts = {c["layout_id"] for c in catalog["cases"] if c["scenario_card_id"] == "FP"}
    ids = {c["case_id"] for c in catalog["cases"] if c["scenario_card_id"] == "FP"}
    return {
        **catalog,
        "cases": [c for c in catalog["cases"] if c["case_id"] not in ids],
        "geometry_by_layout_id": {k: v for k, v in catalog["geometry_by_layout_id"].items() if k not in layouts},
        "excluded_pairs": [r for r in catalog["excluded_pairs"] if r["case_id"] not in ids],
    }


def train_reuse(catalog, allocation):
    by_id = {c["case_id"]: c for c in catalog["cases"]}
    counts = defaultdict(Counter)
    for family in allocation.by_part["train"]:
        if not family.is_reserve:
            c = by_id[family.case_id]
            counts[c["scenario_card_id"]][c["geometry_sha256"]] += 1
    return {card: {"families": sum(uses.values()), "geometries": len(uses),
                   "mean": sum(uses.values()) / len(uses), "max": max(uses.values())}
            for card, uses in sorted(counts.items())}


def draft_targets(catalog, phases):
    fp = fp_outcome(catalog, phases, draft=True)
    catalog = without_fp(catalog, fp)
    config = world2_split_config(ROOT, fp=fp["included"], enforce_caps=False)
    alloc = SplitAllocation(catalog, config, "d_world_2_draft")
    family_cells, geometry_cells = Counter(), defaultdict(set)
    eval_parts = defaultdict(set)
    by_id = {c["case_id"]: c for c in catalog["cases"]}
    total_cells = defaultdict(set)
    for case in by_id.values():
        if case["case_id"] == ND_COUNTEREXAMPLE:
            continue
        cell = cell_key(case)
        total_cells[cell].add(case["geometry_sha256"])
        if alloc.case_parts.get(case["case_id"]) == "train":
            geometry_cells[cell].add(case["geometry_sha256"])
    for family in alloc.families:
        if not family.is_reserve:
            c = by_id[family.case_id]
            cell = cell_key(c)
            if family.part == "train":
                family_cells[cell] += 1
            else:
                eval_parts[cell].add(family.part)

    accepted, attempted, prior_accepted, prior_attempted = Counter(), Counter(), Counter(), Counter()
    historic = (catalog["layout_diversity"], *catalog["world_diversity"]["phases"])
    for phase in (*historic, *phases):
        for row in phase["cells"]:
            cell = tuple(row["cell"])
            accepted[cell] += row["accepted"]
            attempted[cell] += row["attempted"]
    for phase in phases:
        for row in phase["cells"]:
            cell = tuple(row["cell"])
            prior_accepted[cell] += row["accepted"]
            prior_attempted[cell] += row["attempted"]

    def trial_limit(cell, target):
        remaining = ATTEMPT_MULTIPLIER * (prior_accepted[cell] + target) - prior_attempted[cell]
        return min(ATTEMPT_MULTIPLIER * target, max(0, remaining))

    table, requested = {}, Counter()
    by_card = defaultdict(list)
    for cell, families in sorted(family_cells.items()):
        minimum = ceil(families / 30)
        held = len(eval_parts[cell])
        count = len(geometry_cells[cell])
        target = max(0, minimum - count, minimum + held - len(total_cells[cell]))
        if trial_limit(cell, target):
            requested[cell] = target
        by_card[cell[0]].append(cell)
        table[cell] = {"cell": cell, "families": families, "train_geometries": count,
                       "eval_parts": held, "min_train_at_30": minimum, "cell_deficit": target}
    reuse = train_reuse(catalog, alloc)
    for card, cells in sorted(by_card.items()):
        card_need = max(0, ceil(reuse[card]["families"] / 12) + 3 - reuse[card]["geometries"])
        if reuse[card]["mean"] <= 12 and not any(requested[c] for c in cells):
            continue
        remaining = max(0, card_need - sum(requested[c] for c in cells))
        for _ in range(remaining):
            # Spread across widths proportionally to measured qualification yield.
            # A cell with exhausted attempts can only get extra trials if its design
            # genuinely needs more distinct geometries.
            options = [c for c in cells if trial_limit(c, requested[c] + 1)
                       and requested[c] + len(geometry_cells[c]) < family_cells[c]]
            if not options:
                break
            cell = min(options, key=lambda c: (
                Fraction((requested[c] + 1) * (attempted[c] + 4), accepted[c] + 2), c,
            ))
            requested[cell] += 1
    targets = {cell: (n, trial_limit(cell, n)) for cell, n in requested.items() if n and trial_limit(cell, n)}
    for cell, row in table.items():
        n, limit = targets.get(cell, (0, 0))
        row.update(deficit=n, attempt_limit=limit, train_target=row["train_geometries"] + n)
    return fp, reuse, list(table.values()), targets


def assemble(inputs):
    catalog, additions, phases = append_cases(inputs)
    fp = fp_outcome(catalog, phases)
    catalog = without_fp(catalog, fp)
    config = world2_split_config(ROOT, fp=fp["included"])
    _, _, settings, _, env, *_ = context()
    allocation = SplitAllocation(catalog, config, "d_world_2_release")
    reuse = train_reuse(catalog, allocation)
    over = {k: v for k, v in reuse.items() if v["max"] > 40 or v["mean"] > 12}
    if over or len(allocation.by_part["train"]) != 10_000:
        raise ValueError(f"p1-v6 train reuse exceeds the hard gate: {over}")
    if fp["included"]:
        fp["train_geometries"] = reuse["FP"]["geometries"]
        if fp["train_geometries"] < 96:
            raise ValueError("FP misses its 96-geometry training target")
    if allocation.cards_without_cells:
        raise ValueError(f"ID cards without eligible cells: {allocation.cards_without_cells}")
    nc_fraction = sum(f.stratum.cooperation_class == "NC" for f in allocation.families) / len(allocation.families)
    if not 0.19 <= nc_fraction <= 0.21:
        raise ValueError(f"p1-v6 NC fraction outside [0.19, 0.21]: {nc_fraction}")
    tags = [{"case_id": c["case_id"]} for c in catalog["cases"]]
    factors = {}
    for c in catalog["cases"]:
        polygon = free_space_polygon(catalog["geometry_by_layout_id"][c["layout_id"]]["free_space_polygon_world_m"])
        factors[c["case_id"]] = v4_factors(c, polygon, env, settings)
    complexity = assign(tags, factors, {"version": "complexity_v3"}, direction=DIRECTION, definitions=DEFINITIONS)
    sources = dict(catalog["provenance"]["source_sha256"])
    for phase in phases:
        sources.update(phase["source_sha256"])
    catalog["provenance"] = {
        **catalog["provenance"], "git_commit": _git("rev-parse", "HEAD"),
        "git_dirty": bool(_git("status", "--porcelain")), "source_sha256": sources,
    }
    catalog["complexity"] = complexity
    catalog["complexity_by_case_id"] = {t["case_id"]: t["complexity"] for t in tags}
    catalog["world_diversity_v2"] = {
        "schema_version": 1, "base_catalog": str(BASE.relative_to(ROOT)),
        "base_catalog_sha256": catalog["catalog_sha256"],
        "geometry_count": len({c["geometry_sha256"] for c in catalog["cases"]}),
        "split_config": config, "split_config_sha256": fingerprint(config),
        "eval_iou_by_geometry": allocation.eval_iou_by_geometry,
        "eval_iou_resolution_m": 0.1, "eval_iou_reference": "actual_same_card_train",
        "geometry_quota_transfers": allocation.geometry_quota_transfers,
        "train_reuse_by_card": reuse, "fp": fp, "phases": phases,
        "os_semantics_by_case_id": {**catalog["world_diversity"]["os_semantics_by_case_id"], **{
            c["case_id"]: historic_semantic_annotations(c) for c in additions if c["scenario_card_id"] == "OS"
        }},
    }
    catalog.pop("catalog_sha256")
    catalog["catalog_sha256"] = fingerprint(catalog)
    validate_catalog_human_lanes(catalog)
    validate_catalog_env_rules(catalog)
    return catalog


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qualified", type=Path, nargs="*", default=[])
    dest = parser.add_mutually_exclusive_group(required=True)
    dest.add_argument("--draft", type=Path, help="write next-round targets without publishing a catalog")
    dest.add_argument("--preview", type=Path)
    dest.add_argument("--release-dir", type=Path)
    args = parser.parse_args(argv)
    inputs = [json.loads(p.read_bytes()) for p in args.qualified]
    if args.draft:
        c, _, phases = append_cases(inputs, preview_probes=True)
        fp, stats, table, targets = draft_targets(c, phases)
        _atomic_write(args.draft, [[cell, n, limit] for cell, (n, limit) in sorted(targets.items())])
        print(json.dumps({"fp": fp, "reuse": stats, "cells": table, "next_cases": sum(n for n, _ in targets.values())}, sort_keys=True))
        return 0
    if not inputs:
        parser.error("catalog assembly requires qualification")
    if args.release_dir and _git("status", "--porcelain"):
        parser.error("the release must be assembled from a clean checkout")
    catalog = assemble(inputs)
    if args.preview:
        _atomic_write(args.preview, catalog)
    else:
        config = catalog["world_diversity_v2"]["split_config"]
        StratifiedMasterPlan(catalog, config)
        command = " ".join(["python -m scripts.dataset.world2_release", *(sys.argv[1:] if argv is None else argv)])
        write_catalog_release(catalog, args.release_dir.resolve(), repo=ROOT, command=command)
    print(json.dumps({"cases": len(catalog["cases"]), "catalog_sha256": catalog["catalog_sha256"],
                      "worlds": catalog["world_diversity_v2"]["geometry_count"]}, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
