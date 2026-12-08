"""D-ENV C12: Local-Colab parity on a fixed subset of natural MPPI episodes (part of D19).

    # side A: 12 fixed cases from d_env_dryrun.py --parity-12
    python scripts/diagnostics/d_env_parity.py extract --dryrun dryrun_parity.json --out parity_subset.json
    # side B (the other platform): run the same episodes again and compare
    python scripts/diagnostics/d_env_parity.py check --subset parity_subset.json \\
        --catalog data/catalogs/p1/v3/catalog.json --out parity_check.json --diagnostic-only

Compared per episode: mppi_hard and its first reason, end reason, number of ticks, final
robot position (bit for bit) and the trajectory digest. 12/12 equal -> ``parity_subset_ok``;
any difference is listed and flagged ``platform_mismatch``. D19-PARITY uses the exit status
only to flag incomplete execution when ``--diagnostic-only`` is supplied.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

FIELDS = ("mppi_hard", "mppi_hard_reason", "end_reason", "ticks", "final_robot_xy", "trajectory_sha256")


def extract(dryrun_path: Path, out: Path) -> int:
    dryrun = json.loads(dryrun_path.read_text())
    trials = [{"case_id": r["case_id"], **{k: r[k] for k in (*FIELDS, "episode_seed", "mppi_seed")}}
              for r in dryrun["rows"] if r["status"] == "ok"]
    out.write_text(json.dumps({"platform": dryrun["platform"], "catalog_sha256": dryrun["catalog_sha256"],
                               "trials": trials}, indent=1) + "\n")
    print(json.dumps({"trials": len(trials), "out": str(out)}))
    return 0


def check(subset_path: Path, catalog_path: Path, out: Path, *, diagnostic_only: bool = False) -> int:
    from narrow_nav.dataset.outcome_labels import run_labelled_natural_episode
    from scripts.dataset.d_env_common import _platform

    subset = json.loads(subset_path.read_text())
    catalog = json.loads(catalog_path.read_text())
    if catalog["catalog_sha256"] != subset["catalog_sha256"]:
        raise SystemExit("the subset was run on another catalog")
    by_id = {c["case_id"]: c for c in catalog["cases"]}
    rows = []
    for item in subset["trials"]:
        mine = run_labelled_natural_episode(by_id[item["case_id"]], repo=ROOT,
                                            seeds=(item["episode_seed"], item["mppi_seed"]))
        diffs = [{"field": f, "other": item[f], "here": mine[f]} for f in FIELDS if mine[f] != item[f]]
        rows.append({"case_id": item["case_id"], "equal": not diffs, "diffs": diffs})
        print(json.dumps(rows[-1])[:400], flush=True)
    ok = all(r["equal"] for r in rows) and len(rows) == 12
    result = {"parity_subset_ok": ok, "platform_mismatch": not ok, "trials": len(rows),
              "equal": sum(r["equal"] for r in rows), "other_platform": subset["platform"],
              "this_platform": _platform(), "rows": rows}
    out.write_text(json.dumps(result, indent=1) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "rows"}))
    return 0 if ok or (diagnostic_only and len(rows) == 12) else 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("extract")
    e.add_argument("--dryrun", type=Path, required=True)
    e.add_argument("--out", type=Path, required=True)
    c = sub.add_parser("check")
    c.add_argument("--subset", type=Path, required=True)
    c.add_argument("--catalog", type=Path, required=True)
    c.add_argument("--out", type=Path, required=True)
    c.add_argument("--diagnostic-only", action="store_true",
                   help="report disagreements without failing a completed 12-trial comparison")
    args = parser.parse_args(argv)
    if args.cmd == "extract":
        return extract(args.dryrun, args.out)
    return check(args.subset, args.catalog, args.out, diagnostic_only=args.diagnostic_only)


if __name__ == "__main__":
    raise SystemExit(main())
