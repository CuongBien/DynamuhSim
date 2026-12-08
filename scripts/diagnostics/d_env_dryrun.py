"""D-ENV dry-run: one natural closed-loop MPPI episode per catalog case (or per OS cell).

Production runtime (``outcome_labels.run_labelled_natural_episode``: ORCA H2 steady, VGA RGB-D,
articulated humans, seeds from the case ID). Per run: the post-collection label ``mppi_hard``
(+ first event), the E6 ``stall_onset`` anchors of ``action_branching_v4``, the pre-collection
``complexity_tier`` of the case, and the parity fields (ticks, final robot position, trajectory
digest). The summary gives mppi_hard rates by complexity tier, OS pattern and card: numbers to
report, not targets (researcher 2026-12-07 PM).

    # researcher step "dry-run 1 episode per OS cell" (12 runs)
    python scripts/diagnostics/d_env_dryrun.py --catalog data/catalogs/p1/v1/catalog.json \\
        --one-per-os-cell --out runs/d_env_c/dryrun_os.json --workers 1
    # every case (Colab)
    python scripts/diagnostics/d_env_dryrun.py --catalog ... --out WORK/dryrun_all.json --workers auto
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from collections import defaultdict
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

_CATALOG: dict[str, Any] | None = None


def _load(path: str) -> dict[str, Any]:
    global _CATALOG
    if _CATALOG is None:
        _CATALOG = json.loads(Path(path).read_text(encoding="utf-8"))
    return _CATALOG


def _job(args: tuple[str, str, str, str]) -> dict[str, Any]:
    import resource

    catalog_path, case_id, backend, reaction_class = args
    from narrow_nav.dataset.action_branching import (
        detect_interaction_events,
        load_action_branching_config,
    )
    from narrow_nav.dataset.outcome_labels import run_labelled_natural_episode

    catalog = _load(catalog_path)
    case = next(c for c in catalog["cases"] if c["case_id"] == case_id)
    complexity = catalog.get("complexity_by_case_id", {}).get(case_id, case.get("complexity") or {})
    t0 = time.perf_counter()
    row: dict[str, Any] = {
        "case_id": case_id,
        "scenario_card_id": case["scenario_card_id"],
        "os_pattern": case.get("os_pattern"),
        "os_room_id": case.get("os_room_id"),
        "backend": backend,
        "reaction_class": reaction_class,
        "complexity_tier": complexity.get("complexity_tier"),
        "complexity_score": complexity.get("complexity_score"),
    }
    try:
        run = run_labelled_natural_episode(
            case, repo=ROOT, keep_trajectory=True, backend_id=backend, reaction_class=reaction_class
        )
        ref = run.pop("reference")
        cfg = load_action_branching_config(ROOT / "configs/dataset/action_branching_v4.yaml")
        det = detect_interaction_events(
            ref, cfg.anchor_policy, min_prefix_history_ns=cfg.min_prefix_history_ns,
            grid_dt_ns=cfg.dataset_grid_dt_ns, goal_xy=tuple(case["actors"]["robot"]["goal_world_m"]),
            goal_tolerance_m=run["goal_tolerance_m"],
        )
        stalls = det["stall_anchors"]
        row.update(run)
        row.update(
            status="ok",
            stall_anchor_candidates=sum(s.get("status") in ("candidate", "event_member") for s in stalls),
            stall_dropped=sorted(s.get("reason") for s in stalls if s.get("status") == "dropped"),
            events=len(det["events"]),
        )
    except Exception as exc:  # noqa: BLE001 - recorded, retried on resume
        row.update(status="error", reason=f"{type(exc).__name__}: {exc}"[:300])
    row["diagnostics"] = {"wall_s": round(time.perf_counter() - t0, 1),
                          "peak_rss_mib": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1)}
    return row


def _rates(rows: list[dict[str, Any]], key: str) -> dict[str, Any]:
    acc: dict[str, list[int]] = defaultdict(lambda: [0, 0])
    for r in rows:
        k = r.get(key)
        if k is None:
            continue
        acc[str(k)][0] += int(bool(r["mppi_hard"]))
        acc[str(k)][1] += 1
    return {k: {"hard": h, "runs": n, "rate": h / n} for k, (h, n) in sorted(acc.items())}


def summarize(rows: list[dict[str, Any]]) -> dict[str, Any]:
    ok = [r for r in rows if r["status"] == "ok"]
    reasons: dict[str, int] = defaultdict(int)
    for r in ok:
        if r["mppi_hard"]:
            reasons[r["mppi_hard_reason"]] += 1
    return {
        "runs": len(rows),
        "errors": [r for r in rows if r["status"] != "ok"],
        "mppi_hard": sum(bool(r["mppi_hard"]) for r in ok),
        "mppi_hard_first_reason": dict(sorted(reasons.items())),
        "rate_by_complexity_tier": _rates(ok, "complexity_tier"),
        "rate_by_card": _rates(ok, "scenario_card_id"),
        "rate_by_os_pattern": _rates(ok, "os_pattern"),
        "tier_counts": {t: sum(r["complexity_tier"] == t for r in ok) for t in ("easy", "medium", "hard")},
        "stall_anchors": sum(r["stall_anchor_candidates"] for r in ok),
        "runs_with_stall_anchor": sum(1 for r in ok if r["stall_anchor_candidates"]),
        "stall_by_card": {
            card: sum(r["stall_anchor_candidates"] for r in ok if r["scenario_card_id"] == card)
            for card in sorted({r["scenario_card_id"] for r in ok})
        },
        "note": "measurements only, no target (researcher 2026-12-07 PM)",
    }



def stratified_subset(catalog, split_config, extra_count=60):
    """One natural episode per available plan stratum, then distinct hash-sampled cases."""
    from narrow_nav.dataset.master_plan import StratifiedMasterPlan
    from narrow_nav.evaluation.scenario_cards import fingerprint

    allocation = StratifiedMasterPlan(catalog, split_config).allocation
    cells, by_case = {}, {}
    for family in allocation.families:
        if family.is_reserve:
            continue
        s = family.stratum
        entry = (family.case_id, s.backend, s.cooperation_class)
        by_case.setdefault(family.case_id, entry)
        current = cells.get(s)
        if current is None or fingerprint(("d_world_dryrun", entry)) < fingerprint(("d_world_dryrun", current)):
            cells[s] = entry
    selected = [cells[s] for s in sorted(cells)]
    used = {case_id for case_id, _, _ in selected}
    sampled = sorted(set(by_case) - used, key=lambda cid: fingerprint(("d_world_dryrun_extra", cid)))
    return [*selected, *(by_case[cid] for cid in sampled[:extra_count])]

def main(argv: list[str] | None = None) -> int:
    from scripts.dataset.d_env_common import (
        _copy_atomic,
        _platform,
        auto_workers,
        map_fresh,
    )

    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--catalog", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", default="1")
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--one-per-os-cell", action="store_true", help="first case of every OS pattern x room")
    selection.add_argument("--cases", nargs="+")
    selection.add_argument("--stratified", type=Path, metavar="SPLIT_CONFIG")
    selection.add_argument("--parity-12", action="store_true", help="fixed diagnostic sample for the same catalog")
    parser.add_argument("--extra-cases", type=int, default=60)
    parser.add_argument("--platform", choices=("local", "colab"), default="local")
    parser.add_argument("--sync-dir", type=Path, default=None)
    args = parser.parse_args(argv)
    if args.extra_cases < 0:
        parser.error("extra cases must be nonnegative")
    catalog = json.loads(args.catalog.read_text(encoding="utf-8"))
    cases = catalog["cases"]
    plan_config = None
    if args.stratified:
        from narrow_nav.dataset.catalog_release import verify_catalog_release
        from narrow_nav.dataset.splits import load_split_qa_config

        release = verify_catalog_release(args.catalog.resolve(), repo=ROOT)
        plan_config = load_split_qa_config(args.stratified)
        if release is None or release["path"] != plan_config["splits"]["catalog_release"]:
            parser.error("stratified dry-run requires the catalog release pinned by the plan")
        selected = stratified_subset(catalog, plan_config, args.extra_cases)
    elif args.parity_12:
        from narrow_nav.dataset.layout_diversity import ND_COUNTEREXAMPLE
        from narrow_nav.evaluation.scenario_cards import fingerprint

        ids = sorted(
            (c["case_id"] for c in cases if c["case_id"] != ND_COUNTEREXAMPLE
             and "orca" not in c.get("backend_exclusions", {})),
            key=lambda cid: fingerprint(("d_world_parity", cid)),
        )[:12]
        selected = [(cid, "orca", "H2") for cid in ids]
    elif args.one_per_os_cell:
        first: dict[tuple[str, str], str] = {}
        for c in cases:
            if c["scenario_card_id"] == "OS":
                first.setdefault((c["os_pattern"], c["os_room_id"]), c["case_id"])
        selected = [(first[k], "orca", "H2") for k in sorted(first)]
    else:
        selected = [(c["case_id"], "orca", "H2") for c in cases if not args.cases or c["case_id"] in args.cases]
    if not selected:
        parser.error("no eligible dry-run case selected")
    workers = auto_workers()["workers"] if args.workers == "auto" else int(args.workers)
    journal = args.out.with_suffix(".runs.jsonl")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    def key(row):
        return row["case_id"], row.get("backend", "orca"), row.get("reaction_class", "H2")

    platform = {**_platform(), "collection_platform": args.platform}
    done = {}
    if args.sync_dir is not None:
        from scripts.dataset.d_env_common import _restore_journal

        _restore_journal(journal, args.sync_dir)
    if journal.exists():
        for line in journal.read_text(encoding="utf-8").splitlines():
            row = json.loads(line)
            if args.stratified and (row.get("catalog_sha256") != catalog["catalog_sha256"]
                                    or row.get("platform", {}).get("collection_platform") != args.platform):
                parser.error("dry-run journal belongs to a different catalog or platform")
            if row["status"] == "ok":
                done[key(row)] = row
    todo = [i for i in selected if i not in done]
    print(json.dumps({"runs": len(selected), "resumed": len(selected) - len(todo), "workers": workers}), flush=True)
    with journal.open("a", encoding="utf-8") as sink:
        for start in range(0, len(todo), max(1, workers)):
            chunk = todo[start: start + max(1, workers)]
            for row in map_fresh(_job, [(str(args.catalog.resolve()), *i) for i in chunk], workers):
                row.update(platform=platform, catalog_sha256=catalog["catalog_sha256"])
                sink.write(json.dumps(row, sort_keys=True, default=str) + "\n")
                sink.flush()
                os.fsync(sink.fileno())
                if row["status"] == "ok":
                    done[key(row)] = row
                print(json.dumps({k: row.get(k) for k in ("case_id", "status", "end_reason", "mppi_hard",
                                                          "mppi_hard_reason", "complexity_tier", "diagnostics")}), flush=True)
            if args.sync_dir is not None:
                _copy_atomic(journal, args.sync_dir / journal.name)
    rows = [done[i] for i in selected if i in done]
    result = {
        "catalog_sha256": catalog["catalog_sha256"],
        "scope": "stratified" if args.stratified else "parity_12" if args.parity_12 else "one_per_os_cell" if args.one_per_os_cell else "cases",
        "split_config_id": plan_config["config_id"] if plan_config else None,
        "runtime": {"variant": "steady", "sensors": "full_p22_vga",
                    "seeds": "outcome_labels.natural_seeds(case_id)", "label": "outcome_labels.LABEL_VERSION"},
        "platform": platform,
        "summary": summarize(rows),
        "rows": rows,
    }
    args.out.write_text(json.dumps(result, indent=1, default=str) + "\n", encoding="utf-8")
    if args.sync_dir is not None:
        _copy_atomic(args.out, args.sync_dir / args.out.name)
    print(json.dumps(result["summary"], default=str))
    return 0 if len(rows) == len(selected) else 1


if __name__ == "__main__":
    raise SystemExit(main())
