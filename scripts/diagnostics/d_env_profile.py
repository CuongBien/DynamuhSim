"""D-ENV C1: time per phase of OS natural MPPI episodes (cProfile).

Compiles OS candidates (witness search timed as its own phase) and runs the natural closed-loop
MPPI episode of each (production runtime, ORCA H2) under cProfile. Phases:

* ``witness``: candidate compile, space-time witness search included (wall time);
* ``physics``: ``mujoco.mj_step`` (self time);
* ``render_depth`` / ``render_rgb``: the D435i depth and RGB captures (inclusive);
* ``lidar``: the planar LiDAR ray cast (inclusive);
* ``mppi``: ``MPPIController.plan`` (inclusive, cost map included);
* ``humans``: the outermost human backend ``propose`` (inclusive, JuPedSim / ORCA included);
* ``other``: the rest of the episode (engine bookkeeping, synchronizer, I/O).

    python scripts/diagnostics/d_env_profile.py --out runs/d_env_profile.json \\
        --trials "OS_CONVERGE|8x10|0" "OS_SPLIT|6x8|1" "OS_PARALLEL|10x12|0"
"""

from __future__ import annotations

import argparse
import cProfile
import json
import pstats
import resource
import sys
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

PHASES = ("witness", "physics", "render_depth", "render_rgb", "lidar", "mppi", "humans", "other")


def _phases(stats: pstats.Stats, episode_s: float) -> dict[str, float]:
    cum: dict[str, float] = {"render": 0.0, "render_rgb": 0.0, "lidar": 0.0, "mppi": 0.0, "humans": 0.0}
    physics = 0.0
    for (path, _line, name), (_cc, _nc, tt, ct, _callers) in stats.stats.items():  # type: ignore[attr-defined]
        if "mj_step" in name and path == "~":
            physics += tt
        elif path.endswith("depth_camera.py") and name == "capture_rgb":
            cum["render_rgb"] = max(cum["render_rgb"], ct)
        elif path.endswith("depth_camera.py") and name == "capture" :
            cum["render"] = max(cum["render"], ct)
        elif path.endswith("lidar_sensor.py") and name == "capture":
            cum["lidar"] = max(cum["lidar"], ct)
        elif path.endswith("navigation/mppi.py") and name == "plan":
            cum["mppi"] = max(cum["mppi"], ct)
        elif name == "propose" and "/humans/" in path:
            cum["humans"] = max(cum["humans"], ct)
    out = {
        "physics": physics,
        "render_rgb": cum["render_rgb"],
        "render_depth": max(0.0, cum["render"] - cum["render_rgb"]),
        "lidar": cum["lidar"],
        "mppi": cum["mppi"],
        "humans": cum["humans"],
    }
    out["other"] = max(0.0, episode_s - sum(out.values()))
    return out


def profile_trial(pattern: str, room: list[float], trial: int, *, sensors: str) -> dict[str, Any]:
    from scripts.dataset.d_env_common import compile_candidate

    t0 = time.perf_counter()
    try:
        case = compile_candidate(pattern, room, trial)
    except Exception as exc:  # noqa: BLE001 - Rejected, ExcludedCase, ConfigurationError
        return {"trial": [pattern, room, trial], "status": "not_a_candidate", "reason": str(exc)[:200]}
    witness_s = time.perf_counter() - t0
    return profile_case(case, [pattern, room, trial], sensors=sensors, witness_s=witness_s)


def profile_case(case, trial, *, sensors, witness_s=0.0):
    from narrow_nav.dataset.outcome_labels import run_labelled_natural_episode

    profiler = cProfile.Profile()
    t1 = time.perf_counter()
    profiler.enable()
    summary = run_labelled_natural_episode(case, repo=ROOT, sensors=sensors)
    profiler.disable()
    episode_s = time.perf_counter() - t1
    stats = pstats.Stats(profiler)
    phases = {"witness": witness_s, **_phases(stats, episode_s)}
    top = sorted(stats.stats.items(), key=lambda kv: -kv[1][2])[:25]  # type: ignore[attr-defined]
    top_cum = sorted(stats.stats.items(), key=lambda kv: -kv[1][3])[:40]  # type: ignore[attr-defined]
    total = witness_s + episode_s
    return {
        "trial": trial,
        "case_id": case["case_id"],
        "status": "ok",
        "sim_duration_s": summary["duration_s"],
        "wall_s": total,
        "phases_s": phases,
        "phases_pct": {k: 100.0 * v / total for k, v in phases.items()},
        "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
        "top_self_s": [[f"{Path(k[0]).name}:{k[2]}", round(v[2], 3)] for k, v in top],
        "top_cumulative_s": [[f"{Path(k[0]).name}:{k[2]}", round(v[3], 3)] for k, v in top_cum],
    }


def markdown(rows: list[dict[str, Any]]) -> str:
    ok = [r for r in rows if r["status"] == "ok"]
    head = "| Pha | " + " | ".join(r["case_id"] for r in ok) + " | Trung bình |"
    sep = "| --- |" + " ---: |" * (len(ok) + 1)
    lines = [head, sep]
    for phase in PHASES:
        vals = [r["phases_pct"][phase] for r in ok]
        mean = sum(vals) / len(vals) if vals else 0.0
        lines.append(f"| {phase} | " + " | ".join(f"{v:.1f} %" for v in vals) + f" | {mean:.1f} % |")
    lines.append("| wall (s) | " + " | ".join(f"{r['wall_s']:.1f}" for r in ok) + " | |")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, required=True)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--trials", nargs="+")
    source.add_argument("--catalog", type=Path, help="profile three hash-selected OS patterns from this release")
    parser.add_argument("--sensors", default="full_p22_vga")
    args = parser.parse_args(argv)
    rows = []
    if args.catalog:
        from narrow_nav.evaluation.scenario_cards import fingerprint

        catalog = json.loads(args.catalog.read_text())
        eligible = [c for c in catalog["cases"] if c["scenario_card_id"] == "OS"
                    and "orca" not in c.get("backend_exclusions", {})]
        first = {}
        for case in sorted(eligible, key=lambda c: fingerprint(("profile_os", c["case_id"]))):
            first.setdefault(case["os_pattern"], case)
        for case in list(first.values())[:3]:
            rows.append(profile_case(case, case["case_id"], sensors=args.sensors))
            print(json.dumps(rows[-1]), flush=True)
    else:
        trials = args.trials or ["OS_CONVERGE|8x10|0", "OS_SPLIT|6x8|1", "OS_PARALLEL|10x12|0"]
        for spec in trials:
            pattern, room, trial = spec.split("|")
            w, length = (float(x) for x in room.split("x"))
            rows.append(profile_trial(pattern, [w, length], int(trial), sensors=args.sensors))
            print(json.dumps(rows[-1]), flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({"rows": rows, "markdown": markdown(rows)}, indent=1) + "\n")
    print(markdown(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
