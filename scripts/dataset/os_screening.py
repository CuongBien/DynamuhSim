"""D-ENV E5: screen OS candidates with the natural MPPI run and write the selection record.

For every OS pattern x room, candidates are taken in trial (hash) order. Each solvable
candidate whose NC witness replays natively (B2) is screened with up to three fixed MPPI seeds
(B5, ``narrow_nav.dataset.mppi_screening.screen_case``; hard when >= 2 of 3 seeds are hard,
seed 3 only when the first two disagree, each seed stopped at its first hard event, C5). The
cell accepts candidates so that the share of "MPPI hard" cases lies in the configured window
(``cases_per_cell = 4`` with ``hard_fraction = [0.4, 0.6]`` gives 2 hard + 2 not hard) and stops
as soon as it is filled. A pattern stops after ``max_trials_per_pattern`` trials; a cell that
cannot reach the window takes what it has and the record says so.

Results depend only on (case, seed): trials run in parallel batches, but selection only uses
the trial order, so the record is the same for any worker count, order or resume (C2).

Files (C8): every trial is appended to ``<out>.trials.jsonl`` at once (resume skips it); each
finished cell writes ``<out>.cells/<pattern>_<room>.json``; the record ``<out>`` is written
only when every cell is done. ``--sync-dir`` (Google Drive) receives the journal and the cell
file once per finished cell, and the journal is restored from it on a fresh machine.

    python -m scripts.dataset.os_screening --out /content/work/d_env/os_screening_v1.json \\
        --sync-dir /content/drive/MyDrive/DynamuhSim/d_env --workers auto

Smoke run (record marked partial, refused by the catalog compiler):

    python -m scripts.dataset.os_screening --out /tmp/smoke.json --workers 1 \\
        --cells "OS_SPLIT|6x8" --max-trials 4

Time estimate (C9): ``--estimate 3`` screens the first trial of three cells (kept in the
journal) and prints seconds per episode and the worst-case total.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
import time
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from multiprocessing import get_context
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
P1 = ROOT / "configs/dataset/p1_provisional.yaml"
# C2: a screening worker peaks at ~0.8 GiB (measured); keep a margin.
WORKER_RAM_GIB = 1.2
# C2: GPU memory per worker (EGL context + VGA depth/RGB buffers), conservative.
WORKER_GPU_MIB = 400


def _context():
    from omegaconf import OmegaConf

    from narrow_nav.dataset.env_rules import load_env_quantities
    from narrow_nav.dataset.human_articulation_profile import load_profile

    settings = OmegaConf.to_container(OmegaConf.load(P1), resolve=True)
    profile = load_profile(ROOT / settings["human_articulation_profile"], repo_root=ROOT)
    env = load_env_quantities(ROOT, settings, profile)
    return settings, profile, env


def compile_candidate(pattern: str, room: list[float], trial: int, *, with_geometry: bool = False):
    """Generate and compile one OS candidate (witness included); raises ``Rejected``,
    ``ExcludedCase``, ``ValueError`` or ``ConfigurationError`` when it is not a candidate."""
    from omegaconf import OmegaConf

    from narrow_nav.dataset.human_articulation_profile import human_lane_from_wall
    from narrow_nav.dataset.open_space import generate
    from narrow_nav.dataset.scenarios import _compile_open_space_case

    settings, profile, env = _context()
    rules = settings["d_env"]["open_space"]
    human = OmegaConf.load(ROOT / "configs/scenarios/open_space.yaml").human_profile
    lane = human_lane_from_wall(profile, max_speed_mps=float(human.max_speed_mps), human_radius_m=float(human.radius_m))
    ids = [f"human_{k + 1:02d}" for k in range(8)]
    hw = [env.hw_by_human(ids)[i] for i in ids]
    candidate = generate(
        pattern, room, trial, rules, hw, lane_from_wall_m=lane, robot_radius_m=env.limits.radius_m,
        margin_m=env.planning_margin_m, max_human_speed_mps=float(human.max_speed_mps),
        spawn_jitter_m=float(settings["spawn_jitter_m"]),
    )
    case, geometry = _compile_open_space_case(ROOT, settings, env, profile, candidate)
    return (case, geometry, env) if with_geometry else case


def nc_replay(case: dict[str, Any], geometry: dict[str, Any], env) -> dict[str, Any] | None:
    """B2 for OS candidates: the NC witness must replay natively before the candidate is
    screened (None when the candidate does not admit NC)."""
    from narrow_nav.dataset.human_lanes import free_space_polygon
    from narrow_nav.dataset.witness_replay import run_witness_replay

    if not case["solvability"]["noncooperative_allowed"]:
        return None
    polygon = free_space_polygon(geometry["free_space_polygon_world_m"])
    return run_witness_replay(
        case, repo=ROOT, backend_id="scripted_noncoop", goal_tolerance_m=env.goal_tolerance_m, polygon=polygon
    )


def _job(args: tuple[str, list[float], int, bool]) -> dict[str, Any]:
    """Compile one candidate (witness included), replay its NC witness, screen it; never raises."""
    import resource

    pattern, room, trial, early_stop = args
    from narrow_nav.core.errors import ConfigurationError
    from narrow_nav.dataset.mppi_screening import screen_case
    from narrow_nav.dataset.open_space import Rejected
    from narrow_nav.dataset.scenarios import ExcludedCase

    t0 = time.perf_counter()
    row: dict[str, Any] = {"pattern": pattern, "room_m": room, "trial": trial}
    try:
        case, geometry, env = compile_candidate(pattern, room, trial, with_geometry=True)
    except (Rejected, ExcludedCase, ValueError, ConfigurationError) as exc:
        row.update(status="not_a_candidate", reason=(getattr(exc, "reason", None) or str(exc))[:200])
        return row
    row["case_id"] = case["case_id"]
    try:
        replay = nc_replay(case, geometry, env)
        if replay is not None:
            row["nc_replay"] = {
                k: replay[k] for k in ("ok", "end_reason", "contacts", "max_deviation_from_witness_m", "guard_blocked_max")
            }
            if not replay["ok"]:
                row.update(status="not_a_candidate", reason="witness_replay_fail")
                return row
        summary = screen_case(case, repo=ROOT, early_stop=early_stop)
        row.update(summary)
        row["mppi_hard_reason"] = summary["mppi_hard_reasons"] or None
        row["status"] = "screened"
    except Exception as exc:  # noqa: BLE001 - recorded, never hidden
        row.update(status="screening_error", reason=f"{type(exc).__name__}: {exc}"[:300])
    # Diagnostics only (never used for selection): wall time and peak RSS of the worker.
    row["diagnostics"] = {
        "wall_s": round(time.perf_counter() - t0, 1),
        "peak_rss_mib": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1),
    }
    return row


def select_cell(
    rows: list[dict[str, Any]], per_cell: int, window: tuple[float, float], *, final: bool = False
) -> list[dict[str, Any]]:
    """Accept screened candidates in trial order so the hard share stays in ``window``; with
    ``final`` (trial budget spent) the free slots take the next candidates in order."""
    want_hard = math.ceil(window[0] * per_cell)
    max_hard = math.floor(window[1] * per_cell)
    screened = [r for r in sorted(rows, key=lambda r: r["trial"]) if r.get("status") == "screened"]
    chosen: list[dict[str, Any]] = []
    for row in screened:
        hard = sum(r["mppi_hard"] for r in chosen)
        if len(chosen) == per_cell:
            break
        if row["mppi_hard"] and hard < max_hard or not row["mppi_hard"] and len(chosen) - hard < per_cell - want_hard:
            chosen.append(row)
    if final:
        for row in screened:
            if len(chosen) == per_cell:
                break
            if row not in chosen:
                chosen.append(row)
        chosen.sort(key=lambda r: r["trial"])
    return chosen


def _meminfo_gib(key: str) -> float | None:
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            if line.startswith(key + ":"):
                return round(int(line.split()[1]) / 2**20, 2)
    except OSError:
        pass
    return None


def _gpu() -> dict[str, Any] | None:
    try:
        out = subprocess.check_output(
            ("nvidia-smi", "--query-gpu=name,driver_version,memory.total,memory.used,memory.free",
             "--format=csv,noheader,nounits"), text=True, timeout=20,
        ).strip().splitlines()[0]
    except (OSError, subprocess.SubprocessError, IndexError):
        return None
    name, driver, total, used, free = (x.strip() for x in out.split(","))
    return {"name": name, "driver": driver, "memory_total_mib": int(total), "memory_used_mib": int(used),
            "memory_free_mib": int(free)}


def auto_workers() -> dict[str, Any]:
    """C2: min(vCPU - 1, available RAM / 1.2 GiB, free GPU memory / 400 MiB)."""
    cpus = os.cpu_count() or 1
    ram = _meminfo_gib("MemAvailable")
    gpu = _gpu()
    limits = {
        "cpu": max(1, cpus - 1),
        "ram": max(1, int((ram or WORKER_RAM_GIB) // WORKER_RAM_GIB)),
        "gpu": None if gpu is None else max(1, gpu["memory_free_mib"] // WORKER_GPU_MIB),
    }
    workers = min(v for v in limits.values() if v is not None)
    return {"workers": workers, "limits": limits, "vcpu": cpus, "ram_available_gib": ram, "gpu": gpu}


def _platform() -> dict[str, Any]:
    import platform as pf

    import mujoco

    return {
        "node": pf.node(),
        "machine": pf.machine(),
        "python": pf.python_version(),
        "cpu_count": os.cpu_count(),
        "gpu": _gpu(),
        "mujoco": mujoco.__version__,
        "mujoco_gl": os.environ.get("MUJOCO_GL"),
        "bundle": os.environ.get("D_ENV_BUNDLE"),
    }


def map_fresh(fn, items, workers: int):
    """``map`` over spawn worker processes, one fresh process per item (C2).

    A new pool per chunk of ``workers`` items, instead of ``max_tasks_per_child``: in Python
    3.12 a pool whose worker retires after its task budget can hang waiting for a replacement
    (seen on the witness replay smoke). Results come back in item order."""
    items = list(items)
    for start in range(0, len(items), max(1, workers)):
        chunk = items[start: start + max(1, workers)]
        with ProcessPoolExecutor(max_workers=len(chunk), mp_context=get_context("spawn")) as pool:
            yield from pool.map(fn, chunk)


def _key(pattern: str, room: list[float], trial: int) -> str:
    return f"{pattern}|{room[0]:g}x{room[1]:g}|{trial}"


def _copy_atomic(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    tmp = dst.with_name(dst.name + ".tmp")
    shutil.copyfile(src, tmp)
    os.replace(tmp, dst)


def _restore_journal(journal: Path, sync_dir: Path | None) -> None:
    """Fresh machine: continue from the journal on Drive when it is longer than the local one."""
    if sync_dir is None:
        return
    remote = sync_dir / journal.name
    if remote.exists() and (not journal.exists() or remote.stat().st_size > journal.stat().st_size):
        _copy_atomic(remote, journal)


def _progress(state: dict[str, Any], **extra: Any) -> None:
    import resource

    elapsed = time.perf_counter() - state["t0"]
    done = state["cells_done"]
    eta = elapsed / done * (state["cells_total"] - done) if done else None
    print(json.dumps({
        "progress_cells": f"{done}/{state['cells_total']}",
        "pct": round(100.0 * done / max(1, state["cells_total"]), 1),
        "elapsed_min": round(elapsed / 60, 1),
        "eta_min": None if eta is None else round(eta / 60, 1),
        "trials_run": state["trials_run"],
        "parent_rss_mib": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1),
        "children_peak_rss_mib": round(resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss / 1024, 1),
        "ram_available_gib": _meminfo_gib("MemAvailable"),
        "gpu_used_mib": (_gpu() or {}).get("memory_used_mib"),
        **extra,
    }), flush=True)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--sync-dir", type=Path, default=None, help="Drive folder: journal + cell files per cell")
    parser.add_argument("--workers", default="auto", help="worker processes or 'auto' (vCPU - 1, RAM, GPU)")
    parser.add_argument("--patterns", nargs="*", default=None)
    parser.add_argument(
        "--cells", nargs="*", default=None, metavar="PATTERN|WxL",
        help="smoke run: only these cells (the record is marked partial)",
    )
    parser.add_argument(
        "--max-trials", type=int, default=None,
        help="trial cap per cell: < 5 is a smoke run (partial); otherwise the C9 reduction (recorded)",
    )
    parser.add_argument("--no-early-stop", action="store_true", help="run every seed to its end (reference)")
    parser.add_argument("--estimate", type=int, default=None, metavar="N", help="C9: time N trials, print the estimate")
    args = parser.parse_args(argv)
    settings, _, _ = _context()
    rules = settings["d_env"]["open_space"]
    per_cell = int(rules["cases_per_cell"])
    window = tuple(float(x) for x in rules["hard_fraction"])
    patterns = args.patterns or list(rules["patterns"])
    sizing = auto_workers()
    workers = sizing["workers"] if args.workers == "auto" else int(args.workers)
    early_stop = not args.no_early_stop
    budget_full = int(rules["max_trials_per_pattern"]) // len(rules["rooms_m"])
    budget = budget_full if args.max_trials is None else min(budget_full, args.max_trials)
    partial = bool(args.cells or args.patterns or (args.max_trials is not None and args.max_trials < 5))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    journal = args.out.with_suffix(".trials.jsonl")
    cell_dir = args.out.with_suffix(".cells")
    cell_dir.mkdir(parents=True, exist_ok=True)
    _restore_journal(journal, args.sync_dir)
    done: dict[str, dict[str, Any]] = {}
    if journal.exists():
        for line in journal.read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                if row["status"] == "screening_error":
                    continue  # infrastructure failure: screened again on resume
                done[_key(row["pattern"], row["room_m"], row["trial"])] = row
    print(json.dumps({"workers": workers, "sizing": sizing, "resumed_trials": len(done), "partial": partial,
                      "early_stop": early_stop, "trial_budget_per_cell": budget}), flush=True)
    all_cells = [(p, r) for p in patterns for r in rules["rooms_m"]
                 if not args.cells or f"{p}|{r[0]:g}x{r[1]:g}" in args.cells]
    state = {"t0": time.perf_counter(), "cells_done": 0, "cells_total": len(all_cells), "trials_run": 0}
    cells: dict[str, Any] = {}
    with journal.open("a", encoding="utf-8") as sink:
        def run(todo: list[tuple[str, list[float], int]]) -> None:
            for row in map_fresh(_job, [(p, r, t, early_stop) for p, r, t in todo], workers):
                done[_key(row["pattern"], row["room_m"], row["trial"])] = row
                sink.write(json.dumps(row, sort_keys=True) + "\n")
                sink.flush()
                os.fsync(sink.fileno())
                state["trials_run"] += 1

        if args.estimate:
            todo = [(p, r, 0) for p, r in all_cells[: args.estimate] if _key(p, r, 0) not in done]
            t0 = time.perf_counter()
            run(todo)
            rows = [done[_key(p, r, 0)] for p, r in all_cells[: args.estimate]]
            screened = [r for r in rows if r["status"] == "screened" and "diagnostics" in r]
            per_episode = (
                sum(r["diagnostics"]["wall_s"] for r in screened) / max(1, sum(r["seeds_run"] for r in screened))
                if screened else None
            )
            worst_h = None if per_episode is None else len(all_cells) * budget * 3 * per_episode / workers / 3600
            print(json.dumps({"estimate": {
                "trials": len(rows), "wall_s": round(time.perf_counter() - t0, 1),
                "seconds_per_episode": per_episode, "workers": workers, "cells": len(all_cells),
                "trial_budget_per_cell": budget, "worst_case_hours": worst_h,
                "worst_case_rule": "cells x trial budget x 3 seeds x s/episode / workers",
                "reduce_to_100_per_cell": worst_h is not None and worst_h > 8.0,
            }}), flush=True)
            if args.sync_dir is not None:
                _copy_atomic(journal, args.sync_dir / journal.name)
            return 0

        for pattern, room in all_cells:
            key = f"{pattern}|{room[0]:g}x{room[1]:g}"
            rows: list[dict[str, Any]] = []
            trial = 0
            while trial < budget:
                batch = list(range(trial, min(trial + workers, budget)))
                trial = batch[-1] + 1
                run([(pattern, room, t) for t in batch if _key(pattern, room, t) not in done])
                rows.extend(done[_key(pattern, room, t)] for t in batch)
                chosen = select_cell(rows, per_cell, window)
                hard = sum(r["mppi_hard"] for r in chosen)
                if len(chosen) == per_cell and window[0] <= hard / per_cell <= window[1]:
                    break
            chosen = select_cell(rows, per_cell, window, final=True)
            hard = sum(r["mppi_hard"] for r in chosen)
            cells[key] = {
                "pattern": pattern,
                "room_m": room,
                "selected_trials": [r["trial"] for r in chosen],
                "selected_case_ids": [r["case_id"] for r in chosen],
                "hard_count": hard,
                "hard_fraction": hard / len(chosen) if chosen else None,
                "window_reached": len(chosen) == per_cell and window[0] <= hard / per_cell <= window[1],
                "trials": rows,
            }
            cell_file = cell_dir / f"{pattern}_{room[0]:g}x{room[1]:g}.json"
            cell_file.write_text(json.dumps(cells[key], indent=1, sort_keys=True) + "\n", encoding="utf-8")
            state["cells_done"] += 1
            if args.sync_dir is not None:
                _copy_atomic(journal, args.sync_dir / journal.name)
                _copy_atomic(cell_file, args.sync_dir / cell_dir.name / cell_file.name)
            _progress(state, cell=key, hard=hard, window_reached=cells[key]["window_reached"])
    from narrow_nav.dataset.mppi_screening import (
        SCREENING_SEEDS,
        screening_fingerprints,
    )

    record = {
        "schema_version": 2,
        "decision": "D-ENV E5 2026-12-06; B5/C5 2026-12-07",
        "partial": partial,
        "scope": {"patterns": patterns, "cells": args.cells, "max_trials": args.max_trials,
                  "trial_budget_per_cell": budget, "trial_budget_reduced": budget < budget_full},
        "p1_open_space_sha256": sha256(
            json.dumps({k: v for k, v in rules.items() if k != "screening_record"}, sort_keys=True).encode()
        ).hexdigest(),
        "generator_sha256": sha256((ROOT / "src/narrow_nav/dataset/open_space.py").read_bytes()).hexdigest(),
        "fingerprints": screening_fingerprints(ROOT),
        "screening_runtime": {
            "backend": "orca",
            "reaction_class": "H2",
            "variant": "steady",
            "sensors": "full_p22_vga",
            "sensor_mode": "full",
            "seeds": SCREENING_SEEDS,
            "hard_rule": "hard when >= 2 of 3 MPPI seeds are hard; seed 3 only when seeds 1-2 disagree",
            "early_stop": early_stop,
            "nc_witness_replay_before_screening": True,
        },
        "platform": _platform(),
        "workers": workers,
        "worker_sizing": sizing,
        "git": {
            "commit": subprocess.check_output(("git", "-C", str(ROOT), "rev-parse", "HEAD"), text=True).strip(),
            "dirty": bool(subprocess.check_output(("git", "-C", str(ROOT), "status", "--porcelain"), text=True).strip()),
        },
        "cases_per_cell": per_cell,
        "hard_fraction_window": list(window),
        "cells": cells,
    }
    args.out.write_text(json.dumps(record, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    if args.sync_dir is not None:
        _copy_atomic(args.out, args.sync_dir / args.out.name)
    print(json.dumps({"record": str(args.out), "cells": len(cells), "partial": partial,
                      "send_back": str((args.sync_dir or args.out.parent) / args.out.name)}), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
