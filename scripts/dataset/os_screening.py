"""D-ENV E5: screen OS candidates with the natural MPPI run and write the selection record.

For every OS pattern x room, candidates are taken in trial (hash) order; each solvable one is
screened once (``narrow_nav.dataset.mppi_screening``). The cell accepts candidates so that the
share of "MPPI hard" cases lies in the configured window (``cases_per_cell = 4`` with
``hard_fraction = [0.4, 0.6]`` gives 2 hard + 2 not hard). A pattern stops after
``max_trials_per_pattern`` trials; a cell that cannot reach the window then takes what it has
and the record says so. Screening runs in parallel batches, but selection only depends on the
trial order, so the record is the same for any worker count.

    python -m scripts.dataset.os_screening --out configs/dataset/os_screening_v1.json --workers auto

Smoke run (record marked partial, refused by the catalog compiler):

    python -m scripts.dataset.os_screening --out /tmp/smoke.json --workers 1 \\
        --cells "OS_SPLIT|6x8" --max-trials 4
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from multiprocessing import get_context
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
P1 = ROOT / "configs/dataset/p1_provisional.yaml"


def _context():
    from omegaconf import OmegaConf

    from narrow_nav.dataset.env_rules import load_env_quantities
    from narrow_nav.dataset.human_articulation_profile import load_profile

    settings = OmegaConf.to_container(OmegaConf.load(P1), resolve=True)
    profile = load_profile(ROOT / settings["human_articulation_profile"], repo_root=ROOT)
    env = load_env_quantities(ROOT, settings, profile)
    return settings, profile, env


def _job(args: tuple[str, list[float], int]) -> dict[str, Any]:
    """Compile one candidate (witness included) and screen it; never raises."""
    pattern, room, trial = args
    from omegaconf import OmegaConf

    from narrow_nav.core.errors import ConfigurationError
    from narrow_nav.dataset.human_articulation_profile import human_lane_from_wall
    from narrow_nav.dataset.mppi_screening import run_screening_episode
    from narrow_nav.dataset.open_space import Rejected, generate
    from narrow_nav.dataset.scenarios import ExcludedCase, _compile_open_space_case

    settings, profile, env = _context()
    rules = settings["d_env"]["open_space"]
    human = OmegaConf.load(ROOT / "configs/scenarios/open_space.yaml").human_profile
    lane = human_lane_from_wall(profile, max_speed_mps=float(human.max_speed_mps), human_radius_m=float(human.radius_m))
    ids = [f"human_{k + 1:02d}" for k in range(8)]
    hw = [env.hw_by_human(ids)[i] for i in ids]
    row: dict[str, Any] = {"pattern": pattern, "room_m": room, "trial": trial}
    try:
        candidate = generate(
            pattern, room, trial, rules, hw, lane_from_wall_m=lane, robot_radius_m=env.limits.radius_m,
            margin_m=env.planning_margin_m, max_human_speed_mps=float(human.max_speed_mps),
            spawn_jitter_m=float(settings["spawn_jitter_m"]),
        )
        case, _ = _compile_open_space_case(ROOT, settings, env, profile, candidate)
    except (Rejected, ExcludedCase, ValueError, ConfigurationError) as exc:
        row.update(status="not_a_candidate", reason=(getattr(exc, "reason", None) or str(exc))[:200])
        return row
    row["case_id"] = case["case_id"]
    try:
        summary = run_screening_episode(case, repo=ROOT)
        summary["episode_status"] = summary.pop("status")
        row.update(summary)
        row["status"] = "screened"
    except Exception as exc:  # noqa: BLE001 - recorded, never hidden
        row.update(status="screening_error", reason=f"{type(exc).__name__}: {exc}"[:300])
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


def _auto_workers(per_worker_gib: float = 1.5) -> int:
    """One worker per vCPU, capped by available RAM (a screening worker peaks at ~0.8 GiB)."""
    cpus = os.cpu_count() or 1
    available = None
    for line in Path("/proc/meminfo").read_text().splitlines():
        if line.startswith("MemAvailable:"):
            available = int(line.split()[1]) / 2**20
    return max(1, min(cpus, int((available or per_worker_gib) // per_worker_gib)))


def _platform() -> dict[str, Any]:
    import platform as pf

    gpu = None
    try:
        gpu = subprocess.check_output(
            ("nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"), text=True
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        pass
    import mujoco

    return {
        "node": pf.node(),
        "machine": pf.machine(),
        "python": pf.python_version(),
        "cpu_count": os.cpu_count(),
        "gpu": gpu,
        "mujoco": mujoco.__version__,
        "mujoco_gl": os.environ.get("MUJOCO_GL"),
    }


def _key(pattern: str, room: list[float], trial: int) -> str:
    return f"{pattern}|{room[0]:g}x{room[1]:g}|{trial}"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", default="auto", help="worker processes or 'auto' (vCPU, RAM)")
    parser.add_argument("--patterns", nargs="*", default=None)
    parser.add_argument(
        "--cells", nargs="*", default=None, metavar="PATTERN|WxL",
        help="smoke run: only these cells (the record is marked partial)",
    )
    parser.add_argument(
        "--max-trials", type=int, default=None,
        help="smoke run: trial cap per cell (the record is marked partial)",
    )
    args = parser.parse_args(argv)
    settings, _, _ = _context()
    rules = settings["d_env"]["open_space"]
    per_cell = int(rules["cases_per_cell"])
    window = tuple(float(x) for x in rules["hard_fraction"])
    patterns = args.patterns or list(rules["patterns"])
    workers = _auto_workers() if args.workers == "auto" else int(args.workers)
    partial = bool(args.cells or args.max_trials or args.patterns)
    # Every screened trial is appended here at once, so an interrupted run resumes.
    journal = args.out.with_suffix(".trials.jsonl")
    done: dict[str, dict[str, Any]] = {}
    if journal.exists():
        for line in journal.read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                if row["status"] == "screening_error":
                    continue  # infrastructure failure: screened again on resume
                done[_key(row["pattern"], row["room_m"], row["trial"])] = row
    print(json.dumps({"workers": workers, "resumed_trials": len(done), "partial": partial}), flush=True)
    cells: dict[str, Any] = {}
    with (
        ProcessPoolExecutor(max_workers=workers, mp_context=get_context("spawn"), max_tasks_per_child=1) as pool,
        journal.open("a", encoding="utf-8") as sink,
    ):
        for pattern in patterns:
            # The pattern's trial budget is split evenly over its rooms.
            budget = int(rules["max_trials_per_pattern"]) // len(rules["rooms_m"])
            if args.max_trials is not None:
                budget = min(budget, args.max_trials)
            for room in rules["rooms_m"]:
                key = f"{pattern}|{room[0]:g}x{room[1]:g}"
                if args.cells and key not in args.cells:
                    continue
                rows: list[dict[str, Any]] = []
                trial = 0
                while trial < budget:
                    batch = list(range(trial, min(trial + workers, budget)))
                    trial = batch[-1] + 1
                    todo = [t for t in batch if _key(pattern, room, t) not in done]
                    for row in pool.map(_job, [(pattern, room, t) for t in todo]):
                        done[_key(pattern, room, row["trial"])] = row
                        sink.write(json.dumps(row, sort_keys=True) + "\n")
                        sink.flush()
                        os.fsync(sink.fileno())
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
                print(json.dumps({k: v for k, v in cells[key].items() if k != "trials"}), flush=True)
    record = {
        "schema_version": 1,
        "decision": "D-ENV E5 2026-12-06",
        "partial": partial,
        "scope": {"patterns": patterns, "cells": args.cells, "max_trials": args.max_trials},
        "p1_open_space_sha256": sha256(
            json.dumps({k: v for k, v in rules.items() if k != "screening_record"}, sort_keys=True).encode()
        ).hexdigest(),
        "generator_sha256": sha256((ROOT / "src/narrow_nav/dataset/open_space.py").read_bytes()).hexdigest(),
        "screening_runtime": {
            "backend": "orca",
            "reaction_class": "H2",
            "variant": "steady",
            "sensors": "full_p22_vga",
            "mppi_config_sha256": sha256((ROOT / "configs/navigation/mppi_baseline_v1.yaml").read_bytes()).hexdigest(),
            "screening_module_sha256": sha256((ROOT / "src/narrow_nav/dataset/mppi_screening.py").read_bytes()).hexdigest(),
        },
        "platform": _platform(),
        "workers": workers,
        "git": {
            "commit": subprocess.check_output(("git", "-C", str(ROOT), "rev-parse", "HEAD"), text=True).strip(),
            "dirty": bool(subprocess.check_output(("git", "-C", str(ROOT), "status", "--porcelain"), text=True).strip()),
        },
        "cases_per_cell": per_cell,
        "hard_fraction_window": list(window),
        "cells": cells,
    }
    args.out.write_text(json.dumps(record, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
