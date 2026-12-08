"""Qualify D-WORLD-2 worlds in deterministic, resumable native batches."""

from __future__ import annotations

import argparse
import json
import os
import resource
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from fcntl import LOCK_EX, LOCK_NB, flock
from functools import lru_cache
from importlib.metadata import version
from itertools import cycle
from multiprocessing import get_context
from pathlib import Path

from scripts.dataset import layout_diversity as layout
from scripts.dataset import world_diversity as legacy

ROOT = layout.ROOT
BASE = ROOT / "data/catalogs/p1/v3/catalog.json"
FP_TARGET = 20
CIRCLE_TARGET = 16
ATTEMPT_MULTIPLIER = 5
ROOMS = {6.0: (6.0, 8.0), 8.0: (8.0, 10.0), 10.0: (10.0, 12.0)}


@lru_cache(maxsize=1)
def context():
    from narrow_nav.dataset.catalog_release import verify_catalog_release

    verify_catalog_release(BASE, repo=ROOT)
    base = json.loads(BASE.read_bytes())
    rules, _, _, settings, lane, env, bindings, cards = legacy._context()
    return base, rules, settings, lane, env, bindings, cards


def initial_targets(base):
    from narrow_nav.dataset.world_diversity_v4 import FP_WIDTHS

    targets = {("FP", width, ""): FP_TARGET for width in FP_WIDTHS}
    for phase in base["world_diversity"]["phases"]:
        if phase["phase"] != "p0":
            continue
        for row in phase["cells"]:
            cell = tuple(row["cell"])
            if cell[0] == "IN" and row["accepted"] < 8:
                targets[cell] = 8 - row["accepted"]
    targets["OS", 6.0, "OS_CIRCLE"] = CIRCLE_TARGET
    targets["OS", 8.0, "OS_CONVERGE"] = 1
    targets["OS", 10.0, "OS_CONVERGE"] = 1
    return targets


def compile_candidate(job):
    from omegaconf import OmegaConf

    from narrow_nav.core.errors import ConfigurationError
    from narrow_nav.dataset.human_articulation_profile import human_lane_from_wall
    from narrow_nav.dataset.open_space import Rejected
    from narrow_nav.dataset.scenarios import (
        ExcludedCase,
        _compile_open_space_case,
        _compile_solvable_case,
    )
    from narrow_nav.dataset.world_diversity_v4 import (
        FP_SOURCES,
        converge_v4,
        corridor_v4,
        floorplan_candidate,
        small_circle,
    )

    (card, width, pattern), trial, interaction = job
    _, rules, settings, profile, env, bindings, cards = context()
    try:
        if card in ("FP", "OS"):
            human = OmegaConf.load(ROOT / "configs/scenarios/open_space.yaml").human_profile
            speed = float(human.max_speed_mps)
            lane = human_lane_from_wall(profile, max_speed_mps=speed, human_radius_m=float(human.radius_m))
            if card == "FP":
                candidate = floorplan_candidate(width, trial, settings, env, lane)
                family, source, refs = "FP", "FP", FP_SOURCES
            elif pattern == "OS_CIRCLE":
                candidate = small_circle(trial, settings, env)
                family, source, refs = pattern, "crowdnav", rules["worlds"][pattern]["literature_ref"]
            else:
                candidate = converge_v4(ROOMS[width], trial, settings, env)
                family, source, refs = pattern, "arena_semantic_spawn", (FP_SOURCES[1],)
            case, geometry = _compile_open_space_case(ROOT, settings, env, profile, candidate)
        else:
            item, benchmark = cards[card]
            binding = item.get("subtype_bindings", {}).get(interaction, item["binding"])
            variant = corridor_v4(card, width, interaction, trial, settings, rules)
            case, geometry = _compile_solvable_case(
                ROOT, settings, benchmark, binding, bindings[binding], interaction, width, profile, env, variant,
            )
            family = "IN_JUNCTION" if card == "IN" else f"{card}_DIVERSITY"
            source, refs = "hunavsim", (FP_SOURCES[0],)
        legacy.check_qualified_endpoint_spacing(case, env.limits.radius_m, settings["spawn_jitter_m"])
        if not case["solvability"]["noncooperative_allowed"]:
            raise ExcludedCase("no_nc_witness", case["solvability"]["noncooperative"])
    except ExcludedCase as exc:
        return {"reason": exc.reason, "detail": exc.details}
    except Rejected as exc:
        return {"reason": str(exc).split(":")[0], "detail": str(exc)}
    except (ConfigurationError, ValueError) as exc:
        return {"reason": "invalid_geometry_or_roster", "detail": str(exc)}
    case.update(world_family=family, source_family=source, literature_ref=list(refs))
    return {"case": case, "geometry": geometry,
            "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024}


@lru_cache(maxsize=1)
def _reset_catalog():
    """Catalog context of the native reset gate: the release base's backends and D13 profile."""
    from narrow_nav.dataset.catalog_release import verify_catalog_release

    release = ROOT / "data/catalogs/p1/v4/catalog.json"
    verify_catalog_release(release, repo=ROOT)
    catalog = json.loads(release.read_bytes())
    return {"profile": catalog["profile"]}


def _native_reset(case):
    from narrow_nav.dataset.native_reset import reset_case

    return reset_case(case, _reset_catalog(), repo=ROOT)


def fingerprints(base):
    from narrow_nav.dataset.qualification_records import (
        REPLAY_SOURCES,
        source_fingerprints,
    )

    paths = {
        *REPLAY_SOURCES, "src/narrow_nav/dataset/scenarios.py", "scripts/dataset/world2_qualify.py",
        "src/narrow_nav/dataset/world_diversity_v4.py", "src/narrow_nav/dataset/world_semantics.py",
        "src/narrow_nav/simulation/world_geometry.py", "src/narrow_nav/simulation/configuration.py",
        "configs/benchmarks/bindings.yaml",
        "configs/worlds/passing_bay.yaml", "configs/worlds/corridor_l.yaml",
        "configs/worlds/doorway_variant.yaml", "configs/worlds/d_world_intersection.yaml",
        "data/catalogs/p1/v3/catalog.json", "data/catalogs/p1/v3/MANIFEST.json",
        "src/narrow_nav/dataset/native_reset.py", "src/narrow_nav/dataset/collection_runtime.py",
        *base["provenance"]["source_sha256"],
    }
    return source_fingerprints(ROOT, tuple(sorted(paths)))


def qualify(work, targets, workers, batch_ranks, prior, *, probe=None, limits=None):
    from narrow_nav.dataset.cooperation import NONCOOPERATIVE_ENGINE as nc
    from narrow_nav.dataset.layout_diversity import (
        ND_COUNTEREXAMPLE,
        cell_key,
        endpoints,
        near_duplicate,
        occupancy_cells,
    )
    from narrow_nav.dataset.qualification_records import GUARD_LIMIT_SUBSTEPS
    from narrow_nav.evaluation.scenario_cards import fingerprint
    from narrow_nav.humans.jupedsim_bridge.coupled_backend import _native_runtime

    base, rules, settings, _, _, _, cards = context()
    packages = {name: version(name) for name in base["provenance"]["validation_packages"]}
    if packages != base["provenance"]["validation_packages"]:
        raise ValueError("native package versions differ from the pinned v3 release")
    for backend in settings["backends"]:
        if backend.endswith("_jupedsim"):
            _native_runtime(backend, allow_legacy=False)
    sources = fingerprints(base)
    key = fingerprint((sources, packages))
    journal = work / "journal" / key[:16]
    witness_dir, replay_dir, reset_dir = journal / "witness", journal / "replay", journal / "native_reset"
    for folder in (witness_dir, replay_dir, reset_dir):
        folder.mkdir(parents=True, exist_ok=True)
    geometry = dict(base["geometry_by_layout_id"])
    existing = list(base["cases"])
    attempted_before = Counter()
    for item in prior:
        if item["partial"] or item["base_catalog_sha256"] != base["catalog_sha256"] or item["packages"] != packages:
            raise ValueError("the prior qualification belongs to a different base, runtime or trial scope")
        existing.extend(item["cases"])
        geometry.update(item["geometry_by_layout_id"])
        attempted_before.update({tuple(r["cell"]): r["attempted"] for r in item["cells"]})
    occupied = defaultdict(list)
    hashes = {case["geometry_sha256"] for case in existing}
    resolution = rules["novelty"]["resolution_m"]
    for case in existing:
        cell = cell_key(case)
        if cell in targets and case["case_id"] != ND_COUNTEREXAMPLE:
            occupied[cell].append((occupancy_cells(geometry[case["layout_id"]], resolution), endpoints(case)))
    orders = {}
    for cell, target in sorted(targets.items()):
        if target < 1:
            raise ValueError(f"invalid case target for {cell}")
        card = cell[0]
        # Five trials per outstanding case per design round. Use an independent ranked
        # block for each round, so previously attempted hash jobs cannot be drawn twice.
        offset = 1000 * attempted_before[cell]
        count = limits[cell] if limits else ATTEMPT_MULTIPLIER * target
        if not 1 <= count <= ATTEMPT_MULTIPLIER * target:
            raise ValueError(f"invalid attempt limit for {cell}")
        trials = sorted(range(offset, offset + count),
                        key=lambda trial: fingerprint(("d_world_2", cell, trial)))
        interactions = cards[card][0]["interactions"] if card not in ("OS", "FP") else [""]
        orders[cell] = [(cell, t, i) for t, i in zip(trials, cycle(interactions))]
    print(json.dumps({"journal_key": key, "workers": workers, "max_rss_limit_bytes": layout.CAP_BYTES,
                      "case_targets": [[cell, n] for cell, n in sorted(targets.items())]}), flush=True)
    accepted, attempted = defaultdict(list), Counter()
    rejects, pairs, summaries, native_resets = [], [], {}, {}
    began = time.monotonic()
    peak = 0.0
    stop = max(map(len, orders.values()), default=0)
    if probe is not None:
        stop = min(stop, probe)
    with ProcessPoolExecutor(
        max_workers=workers, mp_context=get_context("spawn"), initializer=layout._limit_worker,
    ) as pool:
        for i in range(0, stop, batch_ranks):
            end = min(i + batch_ranks, stop)
            jobs = [(fingerprint(order[k]), order[k]) for k in range(i, end) for cell, order in orders.items()
                    if k < len(order) and len(accepted[cell]) < targets[cell]]
            if not jobs:
                break
            compiled = layout._cached_map(pool, compile_candidate, jobs, witness_dir)
            peak = max(peak, *(row.get("peak_rss_mib", 0.0) for row in compiled.values()))
            rasters, controls = {}, []

            def duplicate(case, cell, raster):
                return case["geometry_sha256"] in hashes or near_duplicate(
                    raster, endpoints(case), occupied[cell], iou=0.95, endpoint_distance=0.3,
                )

            for job_id, (cell, _, _) in jobs:
                if "case" not in compiled[job_id]:
                    continue
                case, geom = (compiled[job_id][k] for k in ("case", "geometry"))
                raster = occupancy_cells(geom, resolution)
                rasters[job_id] = raster
                if not duplicate(case, cell, raster):
                    controls.append((f"{job_id}_{nc}", (case, geom, nc)))
            replays = layout._cached_map(pool, legacy._replay, sorted(controls, key=layout._replay_work), replay_dir)
            coop = []
            for run_id, (case, geom, _) in controls:
                run = replays[run_id]
                if run["ok"] and run["guard_blocked_max"] < GUARD_LIMIT_SUBSTEPS:
                    coop.extend((f"{run_id.removesuffix(f'_{nc}')}_{b}", (case, geom, b)) for b in settings["backends"])
            replays.update(layout._cached_map(pool, legacy._replay, sorted(coop, key=layout._replay_work), replay_dir))
            if replays:
                peak = max(peak, *(r["diagnostics"]["peak_rss_mib"] for r in replays.values()))
            # INTEGRATE (2026-12-08): a case that passes E0-E2, the NC replay, the guard and B4
            # must also build, compile and reset natively under the collection runtime
            # (articulated D13 profile, every allowed backend, both jitter ends).
            provisional = {}
            for job_id, (cell, trial, interaction) in jobs:
                row = compiled[job_id]
                if "reason" in row or job_id not in rasters:
                    continue
                case = deepcopy(row["case"])
                control = replays.get(f"{job_id}_{nc}")
                if duplicate(case, cell, rasters[job_id]) or not control or not control["ok"] \
                        or control["guard_blocked_max"] >= GUARD_LIMIT_SUBSTEPS:
                    continue
                runs = {b: {k: v for k, v in replays[f"{job_id}_{b}"].items() if k != "diagnostics"}
                        for b in (*settings["backends"], nc)}
                result = layout._apply_replay(case, runs, replay_sha=fingerprint(runs),
                                              policy="D-WORLD-2 E0–E2/NC/guard/B4",
                                              record_path="scripts/dataset/world2_qualify.py")
                if "reason" not in result and set(settings["backends"]) - set(case.get("backend_exclusions", ())):
                    provisional[job_id] = case
            resets = layout._cached_map(
                pool, _native_reset, [(f"{job_id}_reset", case) for job_id, case in sorted(provisional.items())],
                reset_dir,
            )
            for job_id, (cell, trial, interaction) in jobs:
                if len(accepted[cell]) >= targets[cell]:
                    continue
                attempted[cell] += 1
                ident = {"cell": cell, "trial": trial, "interaction": interaction}
                row = compiled[job_id]
                if "reason" in row:
                    rejects.append({**ident, **row})
                    continue
                case, geom = deepcopy(row["case"]), row["geometry"]
                if duplicate(case, cell, rasters[job_id]):
                    rejects.append({**ident, "reason": "near_duplicate", "detail": case["case_id"]})
                    continue
                control = replays.get(f"{job_id}_{nc}")
                if not control or not control["ok"] or control["guard_blocked_max"] >= GUARD_LIMIT_SUBSTEPS:
                    rejects.append({**ident, "reason": "nc_replay_not_qualified",
                                    "detail": {k: v for k, v in (control or {}).items() if k != "diagnostics"}})
                    continue
                runs = {b: {k: v for k, v in replays[f"{job_id}_{b}"].items() if k != "diagnostics"}
                        for b in (*settings["backends"], nc)}
                result = layout._apply_replay(case, runs, replay_sha=fingerprint(runs),
                                              policy="D-WORLD-2 E0–E2/NC/guard/B4",
                                              record_path="scripts/dataset/world2_qualify.py")
                pairs.extend(result["pairs"])
                if "reason" in result or not set(settings["backends"]) - set(case.get("backend_exclusions", ())):
                    rejects.append({**ident, "reason": result.get("reason", "all_cooperative_backends_excluded"),
                                    "detail": result.get("detail", case.get("backend_exclusions"))})
                    continue
                reset = resets[f"{job_id}_reset"]
                if not reset["ok"]:
                    rejects.append({**ident, "reason": "native_reset_failed",
                                    "detail": {k: v.get("error") for k, v in reset["runs"].items() if not v["ok"]}})
                    continue
                native_resets[case["case_id"]] = reset
                accepted[cell].append(case)
                occupied[cell].append((rasters[job_id], endpoints(case)))
                hashes.add(case["geometry_sha256"])
                geometry[case["layout_id"]] = geom
                summaries[case["case_id"]] = runs
            print(json.dumps({
                "through_rank": end, "jobs": len(jobs), "native_replays": len(replays),
                "accepted": sum(map(len, accepted.values())), "rejected": len(rejects),
                "elapsed_min": round((time.monotonic() - began) / 60, 2), "peak_worker_rss_mib": round(peak, 1),
            }), flush=True)
    cases = [case for cell in sorted(accepted) for case in accepted[cell]]
    return {
        "schema_version": 1, "partial": probe is not None, "base_catalog_sha256": base["catalog_sha256"],
        "journal_key": key, "packages": packages, "source_sha256": sources, "cases": cases,
        "geometry_by_layout_id": {case["layout_id"]: geometry[case["layout_id"]] for case in cases},
        "witness_replays": summaries, "native_resets": native_resets,
        "excluded_pairs": pairs, "rejected_trials": rejects,
        "cells": [{"cell": cell, "target": target, "attempted": attempted[cell], "accepted": len(accepted[cell]),
                   "attempt_limit": len(orders[cell])} for cell, target in sorted(targets.items())],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", required=True, type=Path)
    parser.add_argument("--workers", type=int, default=10)
    parser.add_argument("--batch-ranks", type=int, default=2)
    parser.add_argument("--targets", type=Path)
    parser.add_argument("--prior", type=Path, nargs="*", default=[])
    parser.add_argument("--probe", type=int)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    if not 1 <= args.workers <= 10 or args.batch_ranks < 1 or (args.probe is not None and args.probe < 1):
        parser.error("worker count must be 1–10 and rank limits positive")
    if any(os.environ.get(k) != "1" for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")):
        parser.error("set OPENBLAS_NUM_THREADS=1 and OMP_NUM_THREADS=1")
    if any(k in os.environ for k in ("DISPLAY", "WAYLAND_DISPLAY")):
        parser.error("run headless with DISPLAY and WAYLAND_DISPLAY unset")
    args.work_dir.mkdir(parents=True, exist_ok=True)
    limits = None
    if args.targets:
        rows = json.loads(args.targets.read_bytes())
        targets = {tuple(row[0]): row[1] for row in rows}
        limits = {tuple(row[0]): row[2] if len(row) == 3 else ATTEMPT_MULTIPLIER * row[1] for row in rows}
    else:
        targets = initial_targets(context()[0])
    with (args.work_dir / "qualify.lock").open("a") as lock:
        flock(lock, LOCK_EX | LOCK_NB)
        result = qualify(args.work_dir, targets, args.workers, args.batch_ranks,
                         [json.loads(p.read_bytes()) for p in args.prior], probe=args.probe, limits=limits)
        layout._atomic_write(args.output, result)
    print(args.output, flush=True)


if __name__ == "__main__":
    main()
