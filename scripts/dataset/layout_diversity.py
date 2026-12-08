"""Qualify catalog p1/v2 with D-ENV witnesses and native replay, without MPPI."""

from __future__ import annotations

import argparse
import json
import os
import resource
import subprocess
import time
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from copy import deepcopy
from functools import lru_cache
from itertools import cycle
from multiprocessing import get_context
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RULES = "configs/dataset/layout_diversity_v2.yaml"
SPLIT_CONFIG = "configs/dataset/d18_splits_qa_v3.yaml"
CAP_BYTES = 4 * 1024**3
ID_SPLIT_COUNT = 3  # train, val_id, test_id


@lru_cache(maxsize=1)
def _context():
    from omegaconf import OmegaConf

    from narrow_nav.dataset.env_rules import load_env_quantities
    from narrow_nav.dataset.human_articulation_profile import load_profile
    from narrow_nav.dataset.scenarios import PBL6_WIDTHS_M
    from narrow_nav.evaluation.scenario_cards import compile_plan

    rules = OmegaConf.to_container(OmegaConf.load(ROOT / RULES), resolve=True)
    if rules["schema_version"] != 1:
        raise ValueError("unsupported layout diversity schema")
    base_path = ROOT / rules["base_catalog"] / "catalog.json"
    base = json.loads(base_path.read_text())
    settings = deepcopy(base["profile"])
    os_rules = settings["d_env"]["open_space"]
    os_rules.update(pillar_count=rules["pillar_count"], layout_diversity=rules)
    lane = load_profile(ROOT / settings["human_articulation_profile"], repo_root=ROOT)
    env = load_env_quantities(ROOT, settings, lane)
    bindings = OmegaConf.to_container(
        OmegaConf.load(ROOT / "configs/benchmarks/bindings.yaml"), resolve=True
    )
    matrix = compile_plan(ROOT, 2, bindings)
    cards = {
        card[:2]: (item, matrix["cards"][card])
        for card, item in settings["cards"].items()
    }
    cells = {
        (code, width, ""): (rules["corridor_candidates_per_cell"], item["interactions"])
        for code, (item, _) in cards.items()
        if code != "IN"
        for width in PBL6_WIDTHS_M
    }
    cells.update(
        {
            ("OS", room[0], pattern): (rules["os_candidates_per_cell"], room)
            for room in os_rules["rooms_m"]
            for pattern in os_rules["patterns"]
        }
    )
    return (
        rules,
        base_path,
        base,
        settings,
        lane,
        env,
        bindings["conditions"],
        cards,
        cells,
    )


def _limit_worker():
    _, hard = resource.getrlimit(resource.RLIMIT_AS)
    cap = CAP_BYTES if hard == resource.RLIM_INFINITY else min(CAP_BYTES, hard)
    resource.setrlimit(resource.RLIMIT_AS, (cap, hard))


def _compile(job):
    from omegaconf import OmegaConf

    from narrow_nav.core.errors import ConfigurationError
    from narrow_nav.dataset.human_articulation_profile import human_lane_from_wall
    from narrow_nav.dataset.layout_diversity import corridor_variant
    from narrow_nav.dataset.open_space import Rejected, generate
    from narrow_nav.dataset.scenarios import (
        ExcludedCase,
        _compile_open_space_case,
        _compile_solvable_case,
    )

    cell, trial, interaction = job
    code, width, pattern = cell
    _, _, _, settings, lane, env, bindings, cards, cells = _context()
    try:
        if code == "OS":
            human = OmegaConf.load(
                ROOT / "configs/scenarios/open_space.yaml"
            ).human_profile
            wall_lane = human_lane_from_wall(
                lane,
                max_speed_mps=float(human.max_speed_mps),
                human_radius_m=float(human.radius_m),
            )
            ids = [f"human_{k + 1:02d}" for k in range(8)]
            candidate = generate(
                pattern,
                cells[cell][1],
                trial,
                settings["d_env"]["open_space"],
                list(env.hw_by_human(ids).values()),
                lane_from_wall_m=wall_lane,
                robot_radius_m=env.limits.radius_m,
                margin_m=env.planning_margin_m,
                max_human_speed_mps=float(human.max_speed_mps),
                spawn_jitter_m=settings["spawn_jitter_m"],
            )
            case, geometry = _compile_open_space_case(
                ROOT, settings, env, lane, candidate
            )
        else:
            item, card = cards[code]
            binding_id = item.get("subtype_bindings", {}).get(
                interaction, item["binding"]
            )
            variant = corridor_variant(code, width, interaction, trial, settings)
            case, geometry = _compile_solvable_case(
                ROOT,
                settings,
                card,
                binding_id,
                bindings[binding_id],
                interaction,
                width,
                lane,
                env,
                variant,
            )
    except ExcludedCase as exc:
        return {"reason": exc.reason, "detail": exc.details}
    except (Rejected, ConfigurationError, ValueError) as exc:
        return {"reason": "invalid_geometry_or_roster", "detail": str(exc)}
    return {
        "case": case,
        "geometry": geometry,
        "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
    }


def _replay(payload):
    from scripts.dataset.witness_replay import replay_one

    case, geometry, backend = payload
    out = replay_one(case, geometry, backend, _context()[5].goal_tolerance_m)
    if out["status"] != "done":
        raise RuntimeError(f"replay infrastructure failure: {out}")
    return out


def _replay_work(job):
    """Submit long, crowded replays first so the batch finishes with fewer idle cores."""
    from narrow_nav.dataset.cooperation import NONCOOPERATIVE_ENGINE

    _, (case, _, backend) = job
    kind = "noncooperative" if backend == NONCOOPERATIVE_ENGINE else "nominal"
    duration = case["solvability"][kind]["witness"]["duration_s"]
    return -(1 + case["people_count"]) * duration


def _mg_deficits(cases, backends, nc):
    coverage = {
        backend: len(
            {
                c["geometry_sha256"]
                for c in cases
                if backend not in c.get("backend_exclusions", {})
                and (backend != nc or c["solvability"]["noncooperative_allowed"])
            }
        )
        for backend in backends
    }
    return {
        backend: ID_SPLIT_COUNT - count
        for backend, count in coverage.items()
        if count < ID_SPLIT_COUNT
    }


def _mg_swap(legacy, selected, candidate, backends, nc, deficits):
    """Replace the latest eligible slot when it improves coverage without a new deficit."""
    for index in reversed(range(len(selected))):
        proposed = [*legacy, *selected[:index], *selected[index + 1 :], candidate]
        after = _mg_deficits(proposed, backends, nc)
        if sum(after.values()) < sum(deficits.values()) and all(
            count <= deficits.get(backend, 0) for backend, count in after.items()
        ):
            return index
    return None


def _apply_replay(case, runs, *, replay_sha, policy, record_path=RULES):
    from narrow_nav.dataset.cooperation import NONCOOPERATIVE_ENGINE as nc
    from narrow_nav.dataset.qualification_records import (
        GUARD_LIMIT_SUBSTEPS,
        apply_records,
        replay_case_fingerprint,
    )

    cid = case["case_id"]
    record = {
        "path": record_path,
        "sha256": replay_sha,
        "cases": {
            cid: {"case_fingerprint": replay_case_fingerprint(case), "backends": runs},
        },
    }
    kept, excluded, pairs = apply_records(
        [case], guard=None, replay=record, nc_backend=nc
    )
    # Keep the historical B4 and NC pair gates. A new pair exceeding the unchanged
    # production guard threshold cannot supply episodes in p1-v4.
    for backend, run in sorted(runs.items()):
        reason = (
            "guard"
            if run["guard_blocked_max"] >= GUARD_LIMIT_SUBSTEPS
            else "replay_simulation_error"
            if run["end_reason"] == "simulation_error"
            else None
        )
        if reason is None:
            continue
        exclusions = case.setdefault("backend_exclusions", {})
        if backend not in exclusions:
            exclusions[backend] = reason
            pairs.append(
                {
                    "case_id": cid,
                    "backend": backend,
                    "scenario_card_id": case["scenario_card_id"],
                    "interaction": case["interaction"],
                    "width_nominal_m": case["width_nominal_m"],
                    "reason": reason,
                    "details": {"guard_blocked_max": run["guard_blocked_max"]},
                }
            )
        if backend == nc and case["solvability"]["noncooperative_allowed"]:
            case["solvability"].update(
                noncooperative_allowed=False, noncooperative_disallowed_reason=reason
            )
    usable = set(runs) - case.get("backend_exclusions", {}).keys()
    if not kept or not usable:
        reason = (
            "guard"
            if any(row["reason"] == "guard" for row in pairs)
            else "all_backends_excluded"
        )
        return {
            "reason": reason,
            "detail": excluded or case.get("backend_exclusions", {}),
            "pairs": pairs,
        }
    case["selection"] = {"rule": policy, "mppi_screened": False}
    return {"case": case, "pairs": pairs}


def _atomic_write(path, value):
    from narrow_nav.dataset.master_plan import canonical_json

    tmp = path.with_suffix(".tmp")
    tmp.write_text(canonical_json(value) + "\n", encoding="utf-8")
    tmp.replace(path)


def _cached_map(pool, fn, jobs, folder):
    pending = {}
    values = {}
    for key, args in jobs:
        path = folder / f"{key}.json"
        if path.exists():
            values[key] = json.loads(path.read_text(encoding="utf-8"))
        else:
            pending[pool.submit(fn, args)] = (key, path)
    failures = []
    for future in as_completed(pending):
        key, path = pending[future]
        try:
            values[key] = future.result()
        except Exception as exc:  # noqa: BLE001 - persist all successful sibling jobs before failing.
            failures.append(f"{key}: {exc}")
        else:
            _atomic_write(path, values[key])
    if failures:
        raise RuntimeError("resume after fixing failed jobs:\n" + "\n".join(failures))
    return values


def _fingerprints(base, base_path):
    from narrow_nav.dataset.qualification_records import (
        REPLAY_SOURCES,
        source_fingerprints,
    )

    relevant = (
        *base["provenance"]["source_sha256"],
        *REPLAY_SOURCES,
        RULES,
        SPLIT_CONFIG,
        "configs/dataset/d18_splits_qa_v2.yaml",
        "configs/worlds/doorway_variant.yaml",
        "src/narrow_nav/simulation/world_geometry.py",
        "src/narrow_nav/dataset/layout_diversity.py",
        "configs/benchmarks/bindings.yaml",
        "scripts/dataset/layout_diversity.py",
        "scripts/dataset/witness_replay.py",
        str(base_path.relative_to(ROOT)),
        str(base_path.with_name("MANIFEST.json").relative_to(ROOT)),
    )
    return source_fingerprints(ROOT, tuple(sorted(set(relevant))))


def qualify(work, workers, *, rounds=None):
    from importlib.metadata import version

    from narrow_nav.dataset.catalog_release import verify_catalog_release
    from narrow_nav.dataset.complexity import assign, case_factors
    from narrow_nav.dataset.cooperation import NONCOOPERATIVE_ENGINE as nc
    from narrow_nav.dataset.env_rules import validate_catalog_env_rules
    from narrow_nav.dataset.human_lanes import (
        free_space_polygon,
        validate_catalog_human_lanes,
    )
    from narrow_nav.dataset.layout_diversity import (
        ND_COUNTEREXAMPLE,
        cell_key,
        endpoints,
        near_duplicate,
        occupancy_cells,
    )
    from narrow_nav.dataset.qualification_records import GUARD_LIMIT_SUBSTEPS
    from narrow_nav.dataset.splits import load_split_qa_config
    from narrow_nav.evaluation.scenario_cards import fingerprint

    rules, base_path, base, settings, _, env, _, _, cells = _context()
    mg_cell = ("MG", 2.1, "")
    legacy_mg = [case for case in base["cases"] if cell_key(case) == mg_cell]
    id_splits = load_split_qa_config(ROOT / SPLIT_CONFIG)["splits"]["in_distribution"]
    id_backends = (*id_splits["backends"], id_splits["noncooperative"]["backend"])
    verify_catalog_release(base_path, repo=ROOT)
    source_sha = _fingerprints(base, base_path)
    packages = {
        name: version(name) for name in base["provenance"]["validation_packages"]
    }
    journal_key = fingerprint({"sources": source_sha, "packages": packages})
    work = work / journal_key[:16]
    witness_dir, replay_dir = work / "witness", work / "replay"
    for folder in (witness_dir, replay_dir):
        folder.mkdir(parents=True, exist_ok=True)
    print(
        json.dumps(
            {"journal": str(work), "workers": workers, "rss_cap_bytes": CAP_BYTES}
        ),
        flush=True,
    )

    layouts = dict(base["geometry_by_layout_id"])
    occupancy = defaultdict(list)
    resolution = rules["duplicate_grid_m"]
    for case in base["cases"]:
        if case["case_id"] != ND_COUNTEREXAMPLE:
            occupancy[cell_key(case)].append(
                (
                    occupancy_cells(layouts[case["layout_id"]], resolution),
                    endpoints(case),
                )
            )

    orders = {}
    for cell, (target, values) in sorted(cells.items()):
        # MG's E1 eligibility is invariant under these draws, which keep its two flow lanes,
        # card and head count. The five excluded cells stay empty.
        if cell[0] == "MG" and cell[1] != 2.1:
            orders[cell] = []
            continue
        trials = sorted(
            range(target * rules["trial_multiplier"]),
            key=lambda t: fingerprint((cell, t)),
        )
        interactions = cycle(values if cell[0] != "OS" else [""])
        orders[cell] = list(zip(trials, interactions))

    accepted = defaultdict(list)
    rejected, pairs = [], []
    replay_summaries = {}
    attempted = defaultdict(int)
    policy = "first qualifying hash-ordered candidates after E1/E2, native replay, guard and near-duplicate screening"
    t0 = time.monotonic()
    budget = max(map(len, orders.values()))
    with ProcessPoolExecutor(
        max_workers=workers, mp_context=get_context("spawn"), initializer=_limit_worker
    ) as pool:
        for index in range(min(budget, rounds) if rounds is not None else budget):
            # MG has a single E1-eligible cell. Look for enough distinct layouts
            # for every ID backend within that cell's original trial budget.
            mg_deficits = _mg_deficits(
                [*legacy_mg, *accepted[mg_cell]], id_backends, nc
            )
            jobs = [
                (fingerprint((cell, order[index])), (cell, *order[index]))
                for cell, order in orders.items()
                if index < len(order)
                and (
                    len(accepted[cell]) < cells[cell][0]
                    or (cell == mg_cell and mg_deficits)
                )
            ]
            if not jobs:
                break
            compiled = _cached_map(pool, _compile, jobs, witness_dir)
            to_replay = []
            pending_mg = []
            rasters = {}
            for key, (cell, trial, interaction) in jobs:
                attempted[cell] += 1
                result = compiled[key]
                if "reason" not in result:
                    case, geometry = result["case"], result["geometry"]
                    raster = occupancy_cells(geometry, resolution)
                    if near_duplicate(
                        raster,
                        endpoints(case),
                        occupancy[cell],
                        iou=rules["duplicate_iou"],
                        endpoint_distance=rules["duplicate_endpoint_distance_m"],
                    ):
                        result = {"reason": "near_duplicate", "detail": case["case_id"]}
                    else:
                        rasters[key] = raster
                        backends = settings["backends"] + (
                            [nc]
                            if case["solvability"]["noncooperative_allowed"]
                            else []
                        )
                        replay_jobs = [
                            (f"{key}_{b}", (case, geometry, b)) for b in backends
                        ]
                        if cell == mg_cell and len(accepted[cell]) == cells[cell][0]:
                            pending_mg = replay_jobs
                        else:
                            to_replay.extend(replay_jobs)
                if "reason" in result:
                    rejected.append(
                        {
                            "cell": cell,
                            "trial": trial,
                            "interaction": interaction,
                            **result,
                        }
                    )
            # For the extra MG trials, measure the still-missing backends first.
            # A trial that cannot add coverage cannot replace one of the eight slots.
            probes = _cached_map(
                pool,
                _replay,
                [job for job in pending_mg if job[1][2] in mg_deficits],
                replay_dir,
            )
            if pending_mg:
                if any(
                    run["guard_blocked_max"] < GUARD_LIMIT_SUBSTEPS
                    and run["end_reason"] != "simulation_error"
                    and (run["backend"] != nc or run["ok"])
                    for run in probes.values()
                ):
                    to_replay.extend(pending_mg)
                else:
                    key, (_, trial, interaction) = next(
                        job for job in jobs if job[1][0] == mg_cell
                    )
                    rasters.pop(key)
                    rejected.append(
                        {
                            "cell": mg_cell,
                            "trial": trial,
                            "interaction": interaction,
                            "reason": "no_backend_coverage_gain",
                            "detail": {
                                key: {
                                    k: v for k, v in row.items() if k != "diagnostics"
                                }
                                for key, row in sorted(probes.items())
                            },
                        }
                    )
            replays = _cached_map(
                pool, _replay, sorted(to_replay, key=_replay_work), replay_dir
            )
            # One candidate per cell per round. Decisions therefore follow hash order
            # regardless of worker count, completion order or which jobs were resumed.
            for key, (cell, trial, interaction) in jobs:
                if key not in rasters:
                    continue
                case, geometry = compiled[key]["case"], compiled[key]["geometry"]
                runs = {
                    b: {
                        k: v
                        for k, v in replays[f"{key}_{b}"].items()
                        if k != "diagnostics"
                    }
                    for b in (*settings["backends"], nc)
                    if f"{key}_{b}" in replays
                }
                replay_sha = fingerprint(runs)
                result = _apply_replay(case, runs, replay_sha=replay_sha, policy=policy)
                pairs.extend(result["pairs"])
                if "reason" in result:
                    rejected.append(
                        {
                            "cell": cell,
                            "trial": trial,
                            "interaction": interaction,
                            "reason": result["reason"],
                            "detail": result["detail"],
                        }
                    )
                    continue
                if cell == mg_cell and len(accepted[cell]) == cells[cell][0]:
                    swap = _mg_swap(
                        legacy_mg, accepted[cell], case, id_backends, nc, mg_deficits
                    )
                    if swap is None:
                        rejected.append(
                            {
                                "cell": cell,
                                "trial": trial,
                                "interaction": interaction,
                                "reason": "no_backend_coverage_gain",
                                "detail": case["case_id"],
                            }
                        )
                        continue
                    old = accepted[cell].pop(swap)
                    occupancy[cell].pop(len(legacy_mg) + swap)
                    replay_summaries.pop(old["case_id"])
                    case["selection"]["coverage_swap_case_id"] = old["case_id"]
                    rejected.append(
                        {
                            "cell": cell,
                            "trial": int(old["case_id"].rsplit("_t", 1)[1]),
                            "interaction": old["interaction"],
                            "reason": "replaced_for_backend_coverage",
                            "detail": {
                                "case_id": old["case_id"],
                                "replacement_case_id": case["case_id"],
                            },
                        }
                    )
                accepted[cell].append(case)
                occupancy[cell].append((rasters[key], endpoints(case)))
                layouts[case["layout_id"]] = geometry
                replay_summaries[case["case_id"]] = runs
            print(
                json.dumps(
                    {
                        "round": index + 1,
                        "jobs": len(jobs),
                        "replay_jobs": len(probes.keys() | replays.keys()),
                        "new_cases": sum(map(len, accepted.values())),
                        "rejected": len(rejected),
                        "max_worker_rss_mib": max(
                            [row.get("peak_rss_mib", 0) for row in compiled.values()]
                            + [
                                row["diagnostics"]["peak_rss_mib"]
                                for row in (probes | replays).values()
                            ]
                        ),
                        "elapsed_min": round((time.monotonic() - t0) / 60, 2),
                    }
                ),
                flush=True,
            )

    if rounds is not None:
        return None
    final_cases = [
        *base["cases"],
        *(case for cell in sorted(cells) for case in accepted[cell]),
    ]
    layouts = {c["layout_id"]: layouts[c["layout_id"]] for c in final_cases}
    # Store the new tag separately: the 87 inherited case payloads keep their exact bytes.
    factor_rows = {
        c["case_id"]: case_factors(
            c,
            free_space_polygon(layouts[c["layout_id"]]["free_space_polygon_world_m"]),
            env,
            settings,
        )
        for c in final_cases
    }
    tags = [{"case_id": c["case_id"]} for c in final_cases]
    complexity = assign(tags, factor_rows, settings["d_env"]["complexity"])
    catalog = {
        **base,
        "profile": settings,
        "provenance": {
            **base["provenance"],
            "git_commit": _git("rev-parse", "HEAD"),
            "git_dirty": bool(_git("status", "--porcelain")),
            "source_sha256": source_sha,
            "validation_packages": packages,
        },
        "cases": final_cases,
        "geometry_by_layout_id": layouts,
        "complexity": complexity,
        "complexity_by_case_id": {tag["case_id"]: tag["complexity"] for tag in tags},
        "excluded_pairs": [*base["excluded_pairs"], *pairs],
        "layout_diversity": {
            "rules_path": RULES,
            "rules": rules,
            "base_catalog_sha256": base["catalog_sha256"],
            "mg_id_layouts_per_backend": ID_SPLIT_COUNT,
            "mg_id_backend_deficits": _mg_deficits(
                [*legacy_mg, *accepted[mg_cell]], id_backends, nc
            ),
            "cells": [
                {
                    "cell": cell,
                    "target_new": target,
                    "attempted": attempted[cell],
                    "accepted": len(accepted[cell]),
                    "unavailable_reason": "corridor_below_multi_min"
                    if not orders[cell]
                    else None,
                }
                for cell, (target, _) in sorted(cells.items())
            ],
            "rejected_trials": rejected,
            "witness_replays": replay_summaries,
        },
    }
    catalog.pop("catalog_sha256")
    catalog["catalog_sha256"] = fingerprint(catalog)
    validate_catalog_human_lanes(catalog)
    validate_catalog_env_rules(catalog)
    return catalog


def _git(*args):
    return subprocess.check_output(("git", "-C", str(ROOT), *args), text=True).strip()


def main(argv=None):
    from fcntl import LOCK_EX, LOCK_NB, flock

    from narrow_nav.dataset.catalog_release import write_catalog_release

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--release-dir", type=Path)
    parser.add_argument("--workers", type=int, required=True)
    parser.add_argument("--smoke-rounds", type=int)
    args = parser.parse_args(argv)
    if args.workers < 1 or (args.smoke_rounds is not None and args.smoke_rounds < 1):
        parser.error("worker and smoke round counts must be positive")
    if (args.release_dir is None) == (args.smoke_rounds is None):
        parser.error("specify either --release-dir or --smoke-rounds")
    if args.release_dir is not None:
        if args.release_dir.exists():
            parser.error("release directory already exists")
        if _git("status", "--porcelain"):
            parser.error("release requires a clean source commit")
    args.work_dir.mkdir(parents=True, exist_ok=True)
    for name in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
        os.environ[name] = "1"
    os.environ.setdefault("MUJOCO_GL", "egl")
    with (args.work_dir / ".lock").open("a") as lock:
        flock(lock, LOCK_EX | LOCK_NB)
        catalog = qualify(args.work_dir, args.workers, rounds=args.smoke_rounds)
        if catalog is not None:
            manifest = write_catalog_release(
                catalog,
                args.release_dir.resolve(),
                repo=ROOT,
                command=(
                    "python -m scripts.dataset.layout_diversity --work-dir runs/d_layout "
                    "--workers 12 --release-dir data/catalogs/p1/v2"
                ),
            )
            print(json.dumps(manifest, sort_keys=True), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
