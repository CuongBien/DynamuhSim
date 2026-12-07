"""D-ENV C0: the speed-ups do not change any result (researcher feedback 2026-12-07).

One comparison on >= 12 OS screening trials (first candidate of every pattern x room, MPPI
seed 0) covers the three result-preserving changes at once:

* REF: reference code (``np.cross`` forward kinematics and the per-pair penetration loop of
  the adapter), every run to its end, 1 worker, trials in order;
* OPT: current code (C1 speed-ups), early stop at the first hard event (C5), N workers,
  trials in reverse order (C2).

PASS when, for every trial, the OPT robot and human trajectories equal the REF ones bit for
bit up to the OPT stop, and the hard label and the first hard event are identical.

    python scripts/diagnostics/d_env_equivalence.py --out runs/d_env_c/equivalence.json --workers 2
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _reference_code() -> None:
    """Patch the C1 speed-ups back to their reference implementations (this process only)."""
    import mujoco
    import numpy as np

    from narrow_nav.simulation.mujoco import adapter as adapter_module
    from narrow_nav.visualization import human_animation

    human_animation._cross = np.cross

    def _geoms_penetrate_any(self, model, data, geoms_a, geoms_b, *, tol=adapter_module.GEOMETRY_TOLERANCE_M):
        xpos = data.geom_xpos
        rbound = model.geom_rbound
        for ga in geoms_a:
            pa = xpos[ga]
            ra = float(rbound[ga])
            for gb in geoms_b:
                pb = xpos[gb]
                dx = float(pa[0] - pb[0])
                dy = float(pa[1] - pb[1])
                dz = float(pa[2] - pb[2])
                limit = ra + float(rbound[gb]) + 0.02
                if dx * dx + dy * dy + dz * dz > limit * limit:
                    continue
                d = float(mujoco.mj_geomDistance(model, data, ga, gb, 0.05, None))
                if d < -tol:
                    return True
        return False

    adapter_module.MuJoCoAdapter._geoms_penetrate_any = _geoms_penetrate_any


def _job(args: tuple[str, list[float], int, str]) -> dict[str, Any]:
    pattern, room, trial, mode = args
    if mode == "ref":
        _reference_code()
    from narrow_nav.dataset.mppi_screening import mppi_seed, run_screening_episode
    from scripts.dataset.os_screening import compile_candidate

    case = compile_candidate(pattern, room, trial)
    t0 = time.perf_counter()
    out = run_screening_episode(
        case, repo=ROOT, mppi_seed_override=mppi_seed(case["case_id"], 0), early_stop=(mode == "opt"),
        keep_trajectory=True,
    )
    traj = out.pop("trajectory")
    return {
        "key": [pattern, room, trial],
        "mode": mode,
        "case_id": case["case_id"],
        "wall_s": round(time.perf_counter() - t0, 1),
        "summary": out,
        "robot_xy": traj["robot_xy"].tobytes().hex(),
        "human_xy": traj["human_xy"].tobytes().hex(),
        "ticks": int(len(traj["robot_xy"]) - 1),
    }


def first_candidates(limit_per_cell: int = 30) -> list[tuple[str, list[float], int]]:
    from scripts.dataset.os_screening import _context, compile_candidate

    settings, _, _ = _context()
    rules = settings["d_env"]["open_space"]
    out = []
    for pattern in rules["patterns"]:
        for room in rules["rooms_m"]:
            for trial in range(limit_per_cell):
                try:
                    compile_candidate(pattern, room, trial)
                except Exception:  # noqa: BLE001, S112 - not a candidate, try the next trial
                    continue
                out.append((pattern, room, trial))
                break
    return out


def compare(ref: dict[str, Any], opt: dict[str, Any]) -> dict[str, Any]:
    n = opt["ticks"] + 1
    rb, ob = bytes.fromhex(ref["robot_xy"]), bytes.fromhex(opt["robot_xy"])
    hb, oh = bytes.fromhex(ref["human_xy"]), bytes.fromhex(opt["human_xy"])
    robot_prefix = rb[: len(ob)] == ob and n <= ref["ticks"] + 1
    human_prefix = hb[: len(oh)] == oh
    same_label = ref["summary"]["mppi_hard"] == opt["summary"]["mppi_hard"]
    same_first = ref["summary"]["first_event"] == opt["summary"]["first_event"]
    full_when_not_hard = opt["summary"]["mppi_hard"] or opt["ticks"] == ref["ticks"]
    return {
        "case_id": ref["case_id"],
        "ref_ticks": ref["ticks"],
        "opt_ticks": opt["ticks"],
        "mppi_hard": ref["summary"]["mppi_hard"],
        "first_event": ref["summary"]["first_event"],
        "robot_prefix_bit_identical": robot_prefix,
        "human_prefix_bit_identical": human_prefix,
        "same_hard_label": same_label,
        "same_first_event": same_first,
        "not_hard_runs_to_the_end": full_when_not_hard,
        "ref_wall_s": ref["wall_s"],
        "opt_wall_s": opt["wall_s"],
        "pass": robot_prefix and human_prefix and same_label and same_first and full_when_not_hard,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--trials", type=int, default=12)
    args = parser.parse_args(argv)
    keys = first_candidates()[: args.trials]
    from scripts.dataset.os_screening import map_fresh

    ref = list(map_fresh(_job, [(p, r, t, "ref") for p, r, t in keys], 1))
    opt = list(map_fresh(_job, [(p, r, t, "opt") for p, r, t in reversed(keys)], args.workers))[::-1]
    rows = [compare(a, b) for a, b in zip(ref, opt, strict=True)]
    ref_s, opt_s = sum(r["ref_wall_s"] for r in rows), sum(r["opt_wall_s"] for r in rows)
    result = {
        "check": "C0 equivalence: reference vs optimized + early stop + workers/order",
        "trials": len(rows),
        "workers_opt": args.workers,
        "pass": all(r["pass"] for r in rows) and len(rows) >= 12,
        "hard_trials": sum(r["mppi_hard"] for r in rows),
        "ref_wall_s": ref_s,
        "opt_wall_s": opt_s,
        "speedup_episode_wall": ref_s / opt_s if opt_s else None,
        "rows": rows,
        "evidence_sha256": hashlib.sha256(json.dumps(rows, sort_keys=True).encode()).hexdigest(),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=1) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "rows"}))
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
