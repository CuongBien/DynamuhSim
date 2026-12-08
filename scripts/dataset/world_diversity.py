"""D-WORLD catalog qualification with hash-ordered, resumable E0–E2/B4 batches."""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import time
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from fcntl import LOCK_EX, LOCK_NB, flock
from functools import lru_cache
from importlib.metadata import version
from itertools import cycle
from multiprocessing import get_context
from pathlib import Path

from scripts.dataset import layout_diversity as layout

ROOT = layout.ROOT
RULES = "configs/dataset/d_world_v3.yaml"
SPLIT = "configs/dataset/d18_splits_qa_v4.yaml"


@lru_cache(maxsize=1)
def _context():
    from omegaconf import OmegaConf

    from narrow_nav.dataset.env_rules import load_env_quantities
    from narrow_nav.dataset.human_articulation_profile import load_profile

    rules = OmegaConf.to_container(OmegaConf.load(ROOT / RULES), resolve=True)
    if rules["schema_version"] != 1:
        raise ValueError("unsupported D-WORLD rules version")
    source = ROOT / rules["base_catalog"] / "catalog.json"
    base = json.loads(source.read_text())
    settings = base["profile"]
    lane = load_profile(ROOT / settings["human_articulation_profile"], repo_root=ROOT)
    env = load_env_quantities(ROOT, settings, lane)
    *_, bindings, cards, _ = layout._context()
    return rules, source, base, settings, lane, env, bindings, cards


def _cells(phase):
    rules, _, _, settings, _, _, _, cards = _context()
    if phase == "p0":
        cells = {
            (card, width, ""): (rules["wide_candidates_per_cell"], cards[card][0]["interactions"])
            for card in ("FA", "OT", "MG") for width in rules["widths_wide_m"]
        }
        cells.update({
            ("IN", width, ""): (rules["in_candidates_per_cell"], cards["IN"][0]["interactions"])
            for width in settings["widths_m"]
        })
        cells.update({
            ("OS", room[0], pattern): (rules["os_candidates_per_cell"], room)
            for room in settings["d_env"]["open_space"]["rooms_m"]
            for pattern in ("OS_CIRCLE", "OS_SQUARE")
        })
        return cells
    raise ValueError(f"unsupported qualification phase: {phase}")


def _candidate(job):
    from narrow_nav.core.errors import ConfigurationError
    from narrow_nav.dataset.open_space import Rejected
    from narrow_nav.dataset.scenarios import (
        ExcludedCase,
        _compile_open_space_case,
        _compile_solvable_case,
    )
    from narrow_nav.dataset.world_diversity import corridor_world, open_space_world

    cell, trial, interaction, room = job
    card, width, pattern = cell
    rules, _, _, settings, lane, env, bindings, cards = _context()
    family = pattern or ("IN_JUNCTION" if card == "IN" else f"{card}_WIDE")
    spec = rules["worlds"][family]
    try:
        if card == "OS":
            candidate = open_space_world(pattern, room, trial, settings, rules, env)
            case, geometry = _compile_open_space_case(ROOT, settings, env, lane, candidate)
        else:
            item, benchmark = cards[card]
            binding = item.get("subtype_bindings", {}).get(interaction, item["binding"])
            candidate = corridor_world(card, width, interaction, trial, settings, rules)
            case, geometry = _compile_solvable_case(
                ROOT, settings, benchmark, binding, bindings[binding], interaction,
                width, lane, env, candidate,
            )
    except ExcludedCase as exc:
        return {"reason": exc.reason, "detail": exc.details}
    except Rejected as exc:
        return {"reason": str(exc).split(":")[0], "detail": str(exc)}
    except (ConfigurationError, ValueError) as exc:
        return {"reason": "invalid_geometry_or_roster", "detail": str(exc)}
    lower, upper = spec["people"]
    if not lower <= case["people_count"] <= upper:
        return {"reason": "head_count_outside_world_family_range", "detail": case["people_count"]}
    if not case["solvability"]["noncooperative_allowed"]:
        return {"reason": "no_nc_witness", "detail": case["solvability"]["noncooperative"].get("reason")}
    case.update(world_family=family, source_family=spec["source_family"], literature_ref=spec["literature_ref"])
    return {"case": case, "geometry": geometry}


def _replay(payload):
    from scripts.dataset.witness_replay import replay_one

    case, geometry, backend = payload
    out = replay_one(case, geometry, backend, _context()[5].goal_tolerance_m)
    if out["status"] != "done":
        raise RuntimeError(f"replay infrastructure failure: {out}")
    return out


def _git(*args):
    return subprocess.check_output(("git", "-C", str(ROOT), *args), text=True).strip()


def _sources(base, source):
    from narrow_nav.dataset.qualification_records import (
        REPLAY_SOURCES,
        source_fingerprints,
    )

    paths = (
        *base["provenance"]["source_sha256"], *REPLAY_SOURCES, RULES,
        str(source.relative_to(ROOT)), str(source.with_name("MANIFEST.json").relative_to(ROOT)),
        "scripts/dataset/world_diversity.py",
        "src/narrow_nav/dataset/world_diversity.py",
        "configs/worlds/d_world_intersection.yaml",
        "src/narrow_nav/simulation/world_geometry.py",
    )
    return source_fingerprints(ROOT, tuple(sorted(set(paths))))


def qualify(work, workers, phase, *, rounds=None, batch_rounds=3, budget_minutes=180):
    from narrow_nav.dataset.catalog_release import verify_catalog_release
    from narrow_nav.dataset.cooperation import NONCOOPERATIVE_ENGINE as nc
    from narrow_nav.dataset.layout_diversity import (
        cell_key,
        endpoints,
        near_duplicate,
        occupancy_cells,
    )
    from narrow_nav.dataset.qualification_records import GUARD_LIMIT_SUBSTEPS
    from narrow_nav.evaluation.scenario_cards import fingerprint
    from narrow_nav.humans.jupedsim_bridge.coupled_backend import _native_runtime

    rules, source, base, settings, *_ = _context()
    for backend in settings["backends"]:
        if backend.endswith("_jupedsim"):
            _native_runtime(backend, allow_legacy=False)
    verify_catalog_release(source, repo=ROOT)
    cells = _cells(phase)
    packages = {name: version(name) for name in base["provenance"]["validation_packages"]}
    sources = _sources(base, source)
    journal_key = fingerprint({"sources": sources, "packages": packages, "phase": phase})
    journal = work / journal_key[:16]
    compile_dir, replay_dir = journal / "witness", journal / "replay"
    for folder in (compile_dir, replay_dir):
        folder.mkdir(parents=True, exist_ok=True)
    print(json.dumps({"journal": str(journal), "workers": workers, "cap_bytes": layout.CAP_BYTES,
                      "phase": phase, "max_candidates": sum(v[0] for v in cells.values()) * rules["trial_multiplier"]}),
          flush=True)

    layouts = dict(base["geometry_by_layout_id"])
    occupied = defaultdict(list)
    geometry_hashes = {c["geometry_sha256"] for c in base["cases"]}
    resolution = rules["novelty"]["resolution_m"]
    for case in base["cases"]:
        key = cell_key(case)
        if key in cells:
            occupied[key].append((occupancy_cells(layouts[case["layout_id"]], resolution), endpoints(case)))
    orders = {}
    unavailable = {}
    for cell, (target, values) in sorted(cells.items()):
        if cell[2] == "OS_CIRCLE" and (min(values) + 0.5 - 2) / 2 < rules["worlds"][cell[2]]["radius_m"][0]:
            unavailable[cell] = "circle_radius_below_minimum_for_room"
        count = 0 if cell in unavailable else target * rules["trial_multiplier"]
        trials = sorted(range(count), key=lambda trial: fingerprint(("d_world", cell, trial)))
        interactions = cycle([""] if cell[0] == "OS" else values)
        orders[cell] = [
            (cell, trial, interaction, values if cell[0] == "OS" else None)
            for trial, interaction in zip(trials, interactions)
        ]
    accepted = defaultdict(list)
    attempted = defaultdict(int)
    rejected, pairs, replay_summaries = [], [], {}
    batches = max(map(len, orders.values())) if rounds is None else rounds
    began = time.monotonic()
    with ProcessPoolExecutor(
        max_workers=workers, mp_context=get_context("spawn"), initializer=layout._limit_worker
    ) as pool:
        for index in range(0, batches, batch_rounds):
            jobs = [
                (fingerprint(order[i]), order[i])
                for i in range(index, min(index + batch_rounds, batches))
                for cell, order in orders.items()
                if i < len(order) and len(accepted[cell]) < cells[cell][0]
            ]
            if not jobs:
                break
            compiled = layout._cached_map(pool, _candidate, jobs, compile_dir)
            rasters, control = {}, []

            def duplicate(case, raster, cell):
                return case["geometry_sha256"] in geometry_hashes or near_duplicate(
                    raster, endpoints(case), occupied[cell], iou=0.95, endpoint_distance=0.3
                )

            for key, (cell, _, _, _) in jobs:
                row = compiled[key]
                if "case" in row:
                    case, geometry = row["case"], row["geometry"]
                    raster = occupancy_cells(geometry, resolution)
                    rasters[key] = raster
                    if not duplicate(case, raster, cell):
                        control.append((f"{key}_{nc}", (case, geometry, nc)))
            replays = layout._cached_map(pool, _replay, sorted(control, key=layout._replay_work), replay_dir)
            cooperative = []
            for key, (case, geometry, _) in control:
                run = replays[key]
                if run["ok"] and run["guard_blocked_max"] < GUARD_LIMIT_SUBSTEPS:
                    prefix = key.removesuffix(f"_{nc}")
                    cooperative.extend((f"{prefix}_{b}", (case, geometry, b)) for b in settings["backends"])
            replays.update(layout._cached_map(pool, _replay, sorted(cooperative, key=layout._replay_work), replay_dir))
            for key, (cell, trial, interaction, _) in jobs:
                if len(accepted[cell]) >= cells[cell][0]:
                    continue
                attempted[cell] += 1
                row = compiled[key]
                trial_id = {"cell": cell, "trial": trial, "interaction": interaction}
                if "reason" in row:
                    rejected.append({**trial_id, **row})
                    continue
                case, geometry = row["case"], row["geometry"]
                if duplicate(case, rasters[key], cell):
                    rejected.append({**trial_id, "reason": "near_duplicate", "detail": case["case_id"]})
                    continue
                run = replays[f"{key}_{nc}"]
                if not run["ok"] or run["guard_blocked_max"] >= GUARD_LIMIT_SUBSTEPS:
                    rejected.append({**trial_id, "reason": "nc_replay_not_qualified",
                                     "detail": {k: v for k, v in run.items() if k != "diagnostics"}})
                    continue
                runs = {
                    b: {k: v for k, v in replays[f"{key}_{b}"].items() if k != "diagnostics"}
                    for b in (*settings["backends"], nc)
                }
                result = layout._apply_replay(
                    case, runs, replay_sha=fingerprint(runs), policy="D-WORLD E0–E2/NC/guard/B4",
                    record_path=RULES,
                )
                pairs.extend(result["pairs"])
                usable_cooperative = set(settings["backends"]) - set(case.get("backend_exclusions", ()))
                if "reason" in result or not usable_cooperative:
                    rejected.append({"cell": cell, "trial": trial, "interaction": interaction,
                                     "reason": result.get("reason", "all_cooperative_backends_excluded"),
                                     "detail": result.get("detail", case.get("backend_exclusions"))})
                    continue
                accepted[cell].append(case)
                occupied[cell].append((rasters[key], endpoints(case)))
                layouts[case["layout_id"]] = geometry
                geometry_hashes.add(case["geometry_sha256"])
                replay_summaries[case["case_id"]] = runs
            elapsed = (time.monotonic() - began) / 60
            print(json.dumps({
                "batch": index // batch_rounds + 1, "through_trial_rank": min(index + batch_rounds, batches),
                "compiled": len(jobs), "replayed": len(replays),
                "accepted": sum(map(len, accepted.values())), "rejected": len(rejected),
                "elapsed_min": round(elapsed, 2), "peak_worker_rss_mib": max(
                    (r["diagnostics"]["peak_rss_mib"] for r in replays.values()), default=0
                ),
            }), flush=True)
            if elapsed >= budget_minutes:
                raise RuntimeError(f"qualification exceeded {budget_minutes} minutes; resume the journal on Colab")
    evidence = {
        "schema_version": 1,
        "phase": phase,
        "base_catalog_sha256": base["catalog_sha256"],
        "journal_key": journal_key,
        "rules_path": RULES,
        "rules": rules,
        "cells": [{"cell": cell, "target_new": target, "attempted": attempted[cell],
                   "accepted": len(accepted[cell]), "unavailable_reason": unavailable.get(cell)}
                  for cell, (target, _) in sorted(cells.items())],
        "rejected_trials": rejected,
        "excluded_pairs": pairs,
        "witness_replays": replay_summaries,
    }
    new_cases = [case for cell in sorted(cells) for case in accepted[cell]]
    return {
        "evidence": evidence,
        "source_sha256": sources,
        "validation_packages": packages,
        "partial": rounds is not None,
        "cases": new_cases,
        "geometry_by_layout_id": {case["layout_id"]: layouts[case["layout_id"]] for case in new_cases},
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", required=True, type=Path)
    parser.add_argument("--phase", default="p0", choices=["p0"])
    parser.add_argument("--workers", type=int, default=min(len(os.sched_getaffinity(0)), 14))
    parser.add_argument("--rounds", type=int, help="measure a limited number of batches without releasing")
    parser.add_argument("--batch-rounds", type=int, default=3)
    parser.add_argument("--budget-minutes", type=int, default=180)
    args = parser.parse_args(argv)
    if min(args.workers, args.batch_rounds, args.budget_minutes) < 1 or (args.rounds is not None and args.rounds < 1):
        parser.error("workers, rounds and budget must be positive")
    args.work_dir.mkdir(parents=True, exist_ok=True)
    with (args.work_dir / f"{args.phase}.lock").open("a") as lock:
        flock(lock, LOCK_EX | LOCK_NB)
        result = qualify(args.work_dir, args.workers, args.phase,
                         rounds=args.rounds, batch_rounds=args.batch_rounds, budget_minutes=args.budget_minutes)
        name = f"{args.phase}_probe.json" if args.rounds is not None else f"{args.phase}_qualified.json"
        layout._atomic_write(args.work_dir / name, result)
        print(args.work_dir / name, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
