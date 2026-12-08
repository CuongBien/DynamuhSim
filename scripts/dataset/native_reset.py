"""Native reset gate over a catalog (case level) or a plan snapshot (family level).

``cases``: every case x allowed backend x {nominal, maximal} spawn jitter, collection runtime.
``families``: every family of a plan snapshot through ``prepare_episode`` and the collector's
reset of the exact record runtime. Both are resumable: one journal file per unit, keyed by
the unit content and the fingerprint of the runtime sources. Results never loosen a gate:
any failure exits 1 and lists the failing units.
"""

from __future__ import annotations

import argparse
import json
import os
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from functools import lru_cache
from hashlib import sha256
from multiprocessing import get_context
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
# Files whose content decides a reset outcome; their digest keys the journal.
RUNTIME_SOURCES = (
    "src/narrow_nav/dataset/native_reset.py",
    "src/narrow_nav/dataset/collection_runtime.py",
    "src/narrow_nav/dataset/collection_runner.py",
    "src/narrow_nav/dataset/cooperation.py",
    "src/narrow_nav/dataset/human_articulation_profile.py",
    "src/narrow_nav/dataset/scenarios.py",
    "src/narrow_nav/dataset/action_branching.py",
    "src/narrow_nav/simulation/configuration.py",
    "src/narrow_nav/simulation/world_builder.py",
    "src/narrow_nav/simulation/world_geometry.py",
    "src/narrow_nav/simulation/lifecycle.py",
    "src/narrow_nav/simulation/mujoco/adapter.py",
    "src/narrow_nav/simulation/mujoco/appearance.py",
    "src/narrow_nav/humans/cooperation.py",
    "configs/dataset/d13_articulated_v4.yaml",
    "configs/dataset/cooperation_v1.yaml",
    "configs/sensors/full_p22_vga.yaml",
    "configs/navigation/mppi_baseline_v1.yaml",
)


def sources_key() -> str:
    digest = sha256()
    for relative in RUNTIME_SOURCES:
        digest.update(relative.encode() + b"\0" + sha256((ROOT / relative).read_bytes()).digest())
    return digest.hexdigest()


@lru_cache(maxsize=2)
def _catalog(path: str) -> dict:
    return json.loads(Path(path).read_bytes())


def _limit_worker() -> None:
    import resource

    cap = 4 * 1024**3
    _, hard = resource.getrlimit(resource.RLIMIT_AS)
    resource.setrlimit(resource.RLIMIT_AS, (cap if hard == resource.RLIM_INFINITY else min(cap, hard), hard))


def _case_job(args):
    catalog_path, case_id = args
    from narrow_nav.dataset.native_reset import reset_case

    catalog = _catalog(catalog_path)
    case = next(c for c in catalog["cases"] if c["case_id"] == case_id)
    began = time.process_time()
    result = reset_case(case, catalog, repo=ROOT)
    result["cpu_s"] = round(time.process_time() - began, 3)
    return result


def _family_job(args):
    catalog_path, record = args
    from narrow_nav.dataset.native_reset import reset_family

    began = time.process_time()
    result = reset_family(record, _catalog(catalog_path), repo=ROOT)
    result["cpu_s"] = round(time.process_time() - began, 3)
    return result


def _run(jobs, fn, journal: Path, workers: int):
    journal.mkdir(parents=True, exist_ok=True)
    results, pending = {}, []
    for key, args in jobs:
        path = journal / f"{key}.json"
        if path.exists():
            results[key] = json.loads(path.read_text(encoding="utf-8"))
        else:
            pending.append((key, args, path))
    began, done = time.monotonic(), 0
    print(json.dumps({"cached": len(results), "pending": len(pending), "workers": workers}), flush=True)
    with ProcessPoolExecutor(max_workers=workers, mp_context=get_context("spawn"), initializer=_limit_worker) as pool:
        futures = {pool.submit(fn, args): (key, path) for key, args, path in pending}
        for future in as_completed(futures):
            key, path = futures[future]
            result = future.result()
            tmp = path.with_suffix(".tmp")
            tmp.write_text(json.dumps(result, sort_keys=True) + "\n", encoding="utf-8")
            tmp.replace(path)
            results[key] = result
            done += 1
            if done % 200 == 0 or done == len(pending):
                print(json.dumps({"done": done, "of": len(pending),
                                  "elapsed_min": round((time.monotonic() - began) / 60, 2)}), flush=True)
    return results


def main(argv=None) -> int:
    from narrow_nav.evaluation.scenario_cards import fingerprint

    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("cases", "families"):
        command = sub.add_parser(name)
        command.add_argument("--catalog", type=Path, required=True)
        command.add_argument("--work-dir", type=Path, required=True)
        command.add_argument("--workers", type=int, default=8)
        command.add_argument("--out", type=Path, required=True)
        if name == "cases":
            command.add_argument("--case-ids", type=Path, help="JSON list; default every case")
        else:
            command.add_argument("--snapshot", type=Path, required=True)
    args = parser.parse_args(argv)
    if not 1 <= args.workers <= 10:
        parser.error("use 1-10 workers")
    if any(os.environ.get(k) != "1" for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")):
        parser.error("set OPENBLAS_NUM_THREADS=1 and OMP_NUM_THREADS=1")
    if any(k in os.environ for k in ("DISPLAY", "WAYLAND_DISPLAY")):
        parser.error("run headless with DISPLAY and WAYLAND_DISPLAY unset")
    catalog_path = str(args.catalog.resolve())
    catalog = _catalog(catalog_path)
    key = sources_key()
    journal = args.work_dir / "journal" / f"{args.command}_{key[:16]}"
    began = time.monotonic()
    if args.command == "cases":
        wanted = set(json.loads(args.case_ids.read_bytes())) if args.case_ids else None
        jobs = [
            (fingerprint((case, "case")), (catalog_path, case["case_id"]))
            for case in catalog["cases"] if wanted is None or case["case_id"] in wanted
        ]
        results = _run(jobs, _case_job, journal, args.workers)
        rows = sorted(results.values(), key=lambda r: r["case_id"])
        failures = [r for r in rows if not r["ok"]]
        summary = {
            "gate": "native_reset_v1/cases", "catalog_sha256": catalog["catalog_sha256"],
            "sources_key": key, "cases": len(rows), "resets": sum(len(r["runs"]) for r in rows),
            "failed_cases": [{"case_id": r["case_id"], "runs": {k: v.get("error") for k, v in r["runs"].items() if not v["ok"]}}
                             for r in failures],
            "cpu_s_total": round(sum(r["cpu_s"] for r in rows), 1),
        }
    else:
        jobs = []
        with args.snapshot.open(encoding="utf-8") as stream:
            header = json.loads(stream.readline())
            seen = set()
            for line in stream:
                record = json.loads(line)
                family = record["branch_family_id"]
                if family in seen:
                    continue  # both members share the runtime of their family
                seen.add(family)
                jobs.append((fingerprint((record["config_sha256"], family, "family")), (catalog_path, record)))
        results = _run(jobs, _family_job, journal, args.workers)
        rows = sorted(results.values(), key=lambda r: r["logical_index"])
        failures = [r for r in rows if not r["ok"]]
        summary = {
            "gate": "native_reset_v1/families", "plan_id": header["plan_id"],
            "catalog_sha256": catalog["catalog_sha256"], "sources_key": key, "families": len(rows),
            "colliders": sorted({r.get("human_collider_mode") for r in rows if r["ok"]}),
            "failed_families": [{k: r.get(k) for k in ("logical_index", "case_id", "backend", "stage", "error")} for r in failures],
            "cpu_s_total": round(sum(r["cpu_s"] for r in rows), 1),
        }
    summary["wall_min"] = round((time.monotonic() - began) / 60, 2)
    summary["records_sha256"] = fingerprint(rows)
    args.out.write_text(json.dumps({"summary": summary, "rows": rows}, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(summary, sort_keys=True, indent=1)[:4000], flush=True)
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
