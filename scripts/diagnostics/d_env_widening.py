"""D-ENV E3.2: choose the per-case corridor widening from the guard sweeps.

Inputs: the tuned-parameter p1sweep at the catalog widths (``--base``) and one p1sweep per
trial delta (``--trial DELTA=PATH``), all from ``d13_articulated_readiness.py p1sweep``. For
every case where some backend holds a human for >= ``exclude_min`` substeps at the catalog
width, the smallest delta passing for every backend measured at that width is chosen
(``narrow_nav.dataset.env_rules.choose_width_delta``); none passing keeps delta 0 (guard QA).

    python scripts/diagnostics/d_env_widening.py --base runs/d_env_e3/guard_tuned.json \\
        --trial 0.05=runs/d_env_e3/widen_005.json ... --out runs/d_env_e3/widening_decision.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from narrow_nav.dataset.env_rules import choose_width_delta

BACKENDS = ("orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim")


def _table(path: Path) -> dict[tuple[str, str], int | None]:
    rows = json.loads(path.read_text())["rows"]
    return {
        (r["case_id"], r["backend"]): (r["blocked_substeps_by_actor_max"] if r["status"] == "ok" else None)
        for r in rows
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--base", type=Path, required=True)
    parser.add_argument("--trial", action="append", required=True, metavar="DELTA=PATH")
    parser.add_argument("--exclude-min", type=int, default=250)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    base = _table(args.base)
    trials = {float(d): _table(Path(p)) for d, p in (item.split("=", 1) for item in args.trial)}
    flagged = sorted({c for (c, _), v in base.items() if v is not None and v >= args.exclude_min})
    decisions = {}
    for case in flagged:
        required = [b for b in BACKENDS if base.get((case, b)) is not None]
        results = {d: {b: t.get((case, b)) for b in BACKENDS} for d, t in trials.items()}
        decisions[case] = {
            **choose_width_delta(results, exclude_min=args.exclude_min, required=required),
            "measured_at_catalog_width": required,
            "max_blocked_by_delta": {"catalog": {b: base.get((case, b)) for b in BACKENDS},
                                     **{f"{d:.2f}": r for d, r in sorted(results.items())}},
        }
    out = {
        "exclude_min_substeps": args.exclude_min,
        "flagged_cases": flagged,
        "decisions": decisions,
        "width_delta_overrides_m": {c: d["delta_m"] for c, d in decisions.items() if d["status"] == "widened"},
    }
    args.out.write_text(json.dumps(out, indent=1, sort_keys=True) + "\n")
    print(json.dumps({c: (d["status"], d["delta_m"]) for c, d in decisions.items()}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
