"""D-ENV C12: Local-Colab parity on a fixed subset of the E5 screening (closes part of D19).

    # Colab: 12 trials (the first selected trial of every cell) with their per-seed results
    python scripts/diagnostics/d_env_parity.py extract --record os_screening_v1.json --out parity_subset.json
    # Local (4 GB cgroup, 1 worker): run the same trials again and compare
    python scripts/diagnostics/d_env_parity.py check --subset parity_subset.json --out parity_check.json

Compared per seed: hard / not hard, number of ticks, final robot position (bit for bit) and
the trajectory digest. 12/12 equal -> ``parity_subset_ok``; any difference is listed and the
Colab record stays authoritative with the flag ``platform_mismatch``.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

FIELDS = ("mppi_hard", "ticks", "final_robot_xy", "trajectory_sha256", "first_event", "end_reason")


def extract(record_path: Path, out: Path) -> int:
    record = json.loads(record_path.read_text())
    subset = []
    for key, cell in sorted(record["cells"].items()):
        rows = {r["trial"]: r for r in cell["trials"]}
        if not cell["selected_trials"]:
            continue
        row = rows[cell["selected_trials"][0]]
        subset.append({
            "cell": key, "pattern": row["pattern"], "room_m": row["room_m"], "trial": row["trial"],
            "case_id": row["case_id"], "mppi_hard": row["mppi_hard"],
            "seeds": [{k: s.get(k) for k in (*FIELDS, "mppi_seed")} for s in row["seeds"]],
        })
    out.write_text(json.dumps({"platform": record["platform"], "commit": record["git"]["commit"],
                               "early_stop": record["screening_runtime"]["early_stop"], "trials": subset}, indent=1) + "\n")
    print(json.dumps({"trials": len(subset), "out": str(out)}))
    return 0


def check(subset_path: Path, out: Path) -> int:
    from narrow_nav.dataset.mppi_screening import run_screening_episode
    from scripts.dataset.os_screening import _platform, compile_candidate

    subset = json.loads(subset_path.read_text())
    rows = []
    for item in subset["trials"]:
        case = compile_candidate(item["pattern"], item["room_m"], item["trial"])
        assert case["case_id"] == item["case_id"], item
        diffs = []
        for colab in item["seeds"]:
            local = run_screening_episode(case, repo=ROOT, mppi_seed_override=colab["mppi_seed"],
                                          early_stop=subset["early_stop"])
            for field in FIELDS:
                if local.get(field) != colab.get(field):
                    diffs.append({"mppi_seed": colab["mppi_seed"], "field": field,
                                  "colab": colab.get(field), "local": local.get(field)})
        rows.append({"cell": item["cell"], "case_id": item["case_id"], "equal": not diffs, "diffs": diffs})
        print(json.dumps(rows[-1])[:400], flush=True)
    ok = all(r["equal"] for r in rows) and len(rows) == 12
    result = {"parity_subset_ok": ok, "platform_mismatch": not ok, "trials": len(rows),
              "equal": sum(r["equal"] for r in rows), "colab_platform": subset["platform"],
              "local_platform": _platform(), "rows": rows}
    out.write_text(json.dumps(result, indent=1) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "rows"}))
    return 0 if ok else 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("extract")
    e.add_argument("--record", type=Path, required=True)
    e.add_argument("--out", type=Path, required=True)
    c = sub.add_parser("check")
    c.add_argument("--subset", type=Path, required=True)
    c.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    return extract(args.record, args.out) if args.cmd == "extract" else check(args.subset, args.out)


if __name__ == "__main__":
    raise SystemExit(main())
