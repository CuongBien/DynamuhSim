"""D-ENV B2/B4/B5: replay every catalog case's witness natively on every backend.

For each case: ``scripted_noncoop`` replays the NC witness (where NC is allowed; must pass),
every ID/OOD backend replays the nominal witness (recorded only). Each run also measures the
motion-guard blocked substeps per human (guard dry-run), the NC humans' wall clearance (A2) and
the OS_CONVERGE rendezvous timing (B4). See ``narrow_nav.dataset.witness_replay``.

Every (case, backend) run is appended to ``<out>.runs.jsonl`` at once (resume skips it); the
record is written when every run is done, and copied to ``--sync-dir`` with the journal.

    python -m scripts.dataset.witness_replay --catalog /content/work/d_env/catalog_screened.json \\
        --out /content/work/d_env/witness_replay_v1.json --sync-dir /content/drive/MyDrive/DynamuhSim/d_env
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]

_CATALOG: dict[str, Any] | None = None


def _load(catalog_path: str) -> dict[str, Any]:
    global _CATALOG
    if _CATALOG is None:
        _CATALOG = json.loads(Path(catalog_path).read_text(encoding="utf-8"))
    return _CATALOG


def _job(args: tuple[str, str, str]) -> dict[str, Any]:
    catalog_path, case_id, backend = args
    catalog = _load(catalog_path)
    case = next(c for c in catalog["cases"] if c["case_id"] == case_id)
    return replay_one(case, catalog["geometry_by_layout_id"][case["layout_id"]], backend,
                      catalog["env_quantities"]["goal_tolerance_m"])


def replay_one(case, geometry, backend, goal_tolerance_m):
    import resource

    from narrow_nav.dataset.human_lanes import free_space_polygon
    from narrow_nav.dataset.witness_replay import run_witness_replay

    case_id = case["case_id"]
    polygon = free_space_polygon(geometry["free_space_polygon_world_m"])
    t0 = time.perf_counter()
    try:
        out = run_witness_replay(
            case, repo=ROOT, backend_id=backend,
            goal_tolerance_m=float(goal_tolerance_m), polygon=polygon,
        )
        out["status"] = "done"
    except RuntimeError as exc:
        # The simulation itself refused a step (e.g. the JuPedSim coupling: "synchronization
        # footprint intersects geometry" when the open-loop robot is squeezed against a wall or a
        # human). Deterministic, so it is the run's outcome (not ok), not an infrastructure error.
        out = {"case_id": case_id, "backend": backend, "status": "done", "ok": False,
               "end_reason": "simulation_error", "reason": f"{type(exc).__name__}: {exc}"[:300],
               "contacts": [], "reached_goal": False, "guard_blocked_max": 0,
               "max_deviation_from_witness_m": None, "rendezvous": None}
    except Exception as exc:  # noqa: BLE001 - infrastructure: recorded, retried on resume
        out = {"case_id": case_id, "backend": backend, "status": "replay_error",
               "reason": f"{type(exc).__name__}: {exc}"[:300]}
    out["diagnostics"] = {"wall_s": round(time.perf_counter() - t0, 1),
                          "peak_rss_mib": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1)}
    return out


def plan_runs(catalog: dict[str, Any]) -> list[tuple[str, str]]:
    settings = catalog["profile"]
    nc = settings["noncooperative"]["backend"]
    runs = []
    for case in catalog["cases"]:
        for backend in settings["backends"]:
            runs.append((case["case_id"], backend))
        if case["solvability"]["noncooperative_allowed"]:
            runs.append((case["case_id"], nc))
    return runs


def main(argv: list[str] | None = None) -> int:
    from narrow_nav.dataset.qualification_records import (
        REPLAY_SOURCES,
        replay_case_fingerprint,
        source_fingerprints,
    )
    from scripts.dataset.d_env_common import (
        _copy_atomic,
        _platform,
        _restore_journal,
        auto_workers,
        map_fresh,
    )

    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--catalog", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--sync-dir", type=Path, default=None)
    parser.add_argument("--workers", default="auto")
    parser.add_argument("--cases", nargs="*", default=None, help="smoke run: only these case IDs (partial)")
    parser.add_argument("--backends", nargs="*", default=None, help="smoke run: only these backends (partial)")
    args = parser.parse_args(argv)
    catalog = json.loads(args.catalog.read_text(encoding="utf-8"))
    runs = [r for r in plan_runs(catalog)
            if (not args.cases or r[0] in args.cases) and (not args.backends or r[1] in args.backends)]
    sizing = auto_workers()
    workers = sizing["workers"] if args.workers == "auto" else int(args.workers)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    journal = args.out.with_suffix(".runs.jsonl")
    _restore_journal(journal, args.sync_dir)
    done: dict[tuple[str, str], dict[str, Any]] = {}
    if journal.exists():
        for line in journal.read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                if row["status"] == "done":
                    done[(row["case_id"], row["backend"])] = row
    todo = [r for r in runs if r not in done]
    print(json.dumps({"runs": len(runs), "resumed": len(runs) - len(todo), "workers": workers, "sizing": sizing}), flush=True)
    t0 = time.perf_counter()
    batch = max(workers * 4, 8)
    with journal.open("a", encoding="utf-8") as sink:
        for start in range(0, len(todo), batch):
            chunk = todo[start: start + batch]
            for row in map_fresh(_job, [(str(args.catalog.resolve()), c, b) for c, b in chunk], workers):
                sink.write(json.dumps(row, sort_keys=True) + "\n")
                sink.flush()
                os.fsync(sink.fileno())
                if row["status"] == "done":
                    done[(row["case_id"], row["backend"])] = row
            if args.sync_dir is not None:
                _copy_atomic(journal, args.sync_dir / journal.name)
            finished = start + len(chunk)
            elapsed = time.perf_counter() - t0
            print(json.dumps({"progress_runs": f"{finished}/{len(todo)}", "pct": round(100 * finished / len(todo), 1),
                              "elapsed_min": round(elapsed / 60, 1),
                              "eta_min": round(elapsed / finished * (len(todo) - finished) / 60, 1)}), flush=True)
    missing = [r for r in runs if r not in done]
    if missing:
        print(json.dumps({"incomplete": len(missing), "example": missing[0], "action": "run the cell again"}), flush=True)
        return 1
    by_id = {c["case_id"]: c for c in catalog["cases"]}
    cases: dict[str, Any] = {}
    for case_id, backend in runs:
        entry = cases.setdefault(case_id, {"case_fingerprint": replay_case_fingerprint(by_id[case_id]), "backends": {}})
        row = dict(done[(case_id, backend)])
        row.pop("diagnostics", None)
        entry["backends"][backend] = row
    record = {
        "schema_version": 1,
        "decision": "D-ENV B2/B4/B5 2026-12-07",
        "partial": bool(args.cases or args.backends),
        "catalog_sha256": catalog["catalog_sha256"],
        "source_sha256": source_fingerprints(ROOT, REPLAY_SOURCES),
        "platform": _platform(),
        "workers": workers,
        "git": {
            "commit": subprocess.check_output(("git", "-C", str(ROOT), "rev-parse", "HEAD"), text=True).strip(),
            "dirty": bool(subprocess.check_output(("git", "-C", str(ROOT), "status", "--porcelain"), text=True).strip()),
        },
        "cases": cases,
    }
    args.out.write_text(json.dumps(record, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    if args.sync_dir is not None:
        _copy_atomic(args.out, args.sync_dir / args.out.name)
    nc_fail = sorted(c for c, e in cases.items() if "scripted_noncoop" in e["backends"] and not e["backends"]["scripted_noncoop"]["ok"])
    print(json.dumps({"record": str(args.out), "cases": len(cases), "nc_replay_fail": nc_fail,
                      "send_back": str((args.sync_dir or args.out.parent) / args.out.name)}), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
