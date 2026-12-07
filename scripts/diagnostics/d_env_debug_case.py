"""D-ENV C10: debug one case (or one test) and keep everything needed to look at it.

    # a catalog case: natural MPPI run (labelled mppi_hard) or witness replay
    python scripts/diagnostics/d_env_debug_case.py --case bc_blind_corner_w150 --mode replay \\
        --backend scripted_noncoop --out-dir /content/work/debug
    # an OS candidate that is not in the catalog
    python scripts/diagnostics/d_env_debug_case.py --os "OS_SPLIT|6x8|3" --mode natural --out-dir ...
    # one pytest node
    python scripts/diagnostics/d_env_debug_case.py --test tests/dataset/test_d_env_a2_nc.py::test_x --out-dir ...

Writes ``<out-dir>/<case>_<mode>_<backend>/``: ``summary.json`` (witness type / clearance,
run outcome, mppi_hard label and reasons, complexity tag, anchors with their rules or drop reasons), ``trajectory.npz``,
``trajectory.png`` (walls, robot and human paths, witness path, robot-human distance over time)
and ``trajectory.gif`` (top-down animation, every 4th control tick).
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _case(args) -> tuple[dict[str, Any], dict[str, Any], float]:
    if args.os:
        from scripts.dataset.d_env_common import compile_candidate

        pattern, room, trial = args.os.split("|")
        w, length = (float(x) for x in room.split("x"))
        case, geometry, env = compile_candidate(pattern, [w, length], int(trial), with_geometry=True)
        return case, geometry, env.goal_tolerance_m
    if args.catalog is not None:
        catalog = json.loads(args.catalog.read_text(encoding="utf-8"))
    else:
        from narrow_nav.dataset.scenarios import compile_catalog

        catalog = compile_catalog(ROOT, ROOT / "configs/dataset/p1_provisional.yaml")
    case = next((c for c in catalog["cases"] if c["case_id"] == args.case), None)
    if case is None:
        excluded = [e for e in catalog.get("excluded_cases", []) if e["case_id"] == args.case]
        raise SystemExit(f"{args.case} is not in the catalog; excluded entries: {json.dumps(excluded)[:2000]}")
    return case, catalog["geometry_by_layout_id"][case["layout_id"]], float(catalog["env_quantities"]["goal_tolerance_m"])


def _witness_info(case: dict[str, Any]) -> dict[str, Any]:
    out = {}
    for key in ("nominal", "noncooperative"):
        w = (case["solvability"].get(key) or {}).get("witness")
        out[key] = None if w is None else {k: w[k] for k in ("type", "duration_s", "min_clearance_m", "limiting")}
    out["noncooperative_allowed"] = case["solvability"]["noncooperative_allowed"]
    out["noncooperative_reference_paths"] = {
        h: {k: p.get(k) for k in ("straight", "min_wall_clearance_m", "length_m")}
        for h, p in case.get("noncooperative_reference_paths", {}).items()
    }
    return out


def _anchors(case, traj, goal_tol) -> dict[str, Any]:
    from narrow_nav.dataset.action_branching import (
        NaturalReferenceTrajectory,
        detect_interaction_events,
        load_action_branching_config,
    )

    cfg = load_action_branching_config(ROOT / "configs/dataset/action_branching_v4.yaml")
    t_ns = np.round(traj["time_s"] * 1e9).astype(np.int64)
    ids = tuple(sorted(h for h in case["actors"] if h != "robot"))
    ref = NaturalReferenceTrajectory(
        time_ns=t_ns, robot_xy=traj["robot_xy"], human_ids=ids, human_xy=traj["human_xy"],
        terminal_time_ns=int(t_ns[-1]), end_reason="debug", status="debug",
    )
    det = detect_interaction_events(
        ref, cfg.anchor_policy, min_prefix_history_ns=cfg.min_prefix_history_ns,
        grid_dt_ns=cfg.dataset_grid_dt_ns, goal_xy=tuple(case["actors"]["robot"]["goal_world_m"]),
        goal_tolerance_m=goal_tol,
    )
    return {
        "events": [
            {"id": e.interaction_event_id, "early_s": e.early_anchor_time_ns / 1e9,
             "late_s": None if e.late_anchor_time_ns is None else e.late_anchor_time_ns / 1e9,
             "late_dropped_reason": e.late_dropped_reason, "members": list(e.member_entity_ids),
             "onsets": [dict(o) for o in e.member_onsets]}
            for e in det["events"]
        ],
        "per_human": det["per_human"],
        "stall_anchors": det.get("stall_anchors", []),
    }


def _plots(out: Path, case, geometry, traj, witness_xy) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image

    poly = geometry["free_space_polygon_world_m"]
    r, h, t = traj["robot_xy"], traj["human_xy"], traj["time_s"]
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(14, 6))
    for ring in [poly["exterior"], *poly["holes"]]:
        ring = np.asarray(ring + ring[:1])
        ax.plot(ring[:, 0], ring[:, 1], "k-", lw=1)
    ax.plot(r[:, 0], r[:, 1], "b-", lw=2, label="robot")
    if witness_xy is not None:
        ax.plot(witness_xy[:, 0], witness_xy[:, 1], "b--", lw=1, label="witness")
    for j in range(h.shape[1]):
        ax.plot(h[:, j, 0], h[:, j, 1], "-", lw=1.5, label=f"human {j + 1}")
        ax.plot(*h[0, j], "o", ms=4)
    ax.plot(*r[0], "bs")
    ax.plot(*case["actors"]["robot"]["goal_world_m"], "b*", ms=12)
    ax.set_aspect("equal")
    ax.legend(fontsize=7)
    ax.set_title(case["case_id"])
    d = np.min(np.hypot(h[:, :, 0] - r[:, None, 0], h[:, :, 1] - r[:, None, 1]), axis=1) if h.shape[1] else np.zeros(len(t))
    bx.plot(t, d)
    bx.set_xlabel("t (s)")
    bx.set_ylabel("min robot-human centre distance (m)")
    bx.grid(True)
    fig.tight_layout()
    fig.savefig(out / "trajectory.png", dpi=110)
    plt.close(fig)
    frames = []
    for k in range(0, len(t), 4):
        fig, ax = plt.subplots(figsize=(5, 5))
        for ring in [poly["exterior"], *poly["holes"]]:
            ring = np.asarray(ring + ring[:1])
            ax.plot(ring[:, 0], ring[:, 1], "k-", lw=1)
        ax.plot(r[: k + 1, 0], r[: k + 1, 1], "b-")
        ax.add_patch(plt.Circle(r[k], 0.18, color="b", alpha=0.5))
        for j in range(h.shape[1]):
            ax.plot(h[: k + 1, j, 0], h[: k + 1, j, 1], "-", lw=1)
            ax.add_patch(plt.Circle(h[k, j], 0.25, color="r", alpha=0.4))
        ax.set_aspect("equal")
        ax.set_title(f"t = {t[k]:.2f} s")
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[:, :, :3]))
        plt.close(fig)
    if frames:
        frames[0].save(out / "trajectory.gif", save_all=True, append_images=frames[1:], duration=200, loop=0)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--case")
    target.add_argument("--os", metavar="PATTERN|WxL|TRIAL")
    target.add_argument("--test", metavar="PYTEST_NODE")
    parser.add_argument("--catalog", type=Path, default=None)
    parser.add_argument("--mode", choices=("natural", "replay"), default="natural")
    parser.add_argument("--backend", default=None, help="natural: orca (default); replay: any backend")
    parser.add_argument("--reaction-class", default="H2", help="natural: H1/H2/H3")
    parser.add_argument("--out-dir", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.test:
        out = args.out_dir / args.test.replace("/", "_").replace("::", "__")
        out.mkdir(parents=True, exist_ok=True)
        proc = subprocess.run((sys.executable, "-B", "-m", "pytest", "-p", "no:cacheprovider", "-vv", "-x",
                               "--tb=long", args.test), cwd=ROOT, capture_output=True, text=True, check=False)
        (out / "pytest.log").write_text(proc.stdout + proc.stderr)
        print(proc.stdout[-4000:])
        print(json.dumps({"exit": proc.returncode, "log": str(out / "pytest.log")}))
        return proc.returncode
    case, geometry, goal_tol = _case(args)
    backend = args.backend or ("orca" if args.mode == "natural" else "scripted_noncoop")
    out = args.out_dir / f"{case['case_id']}_{args.mode}_{backend}"
    out.mkdir(parents=True, exist_ok=True)
    summary: dict[str, Any] = {"case_id": case["case_id"], "mode": args.mode, "backend": backend,
                               "witness": _witness_info(case)}
    witness_xy = None
    summary["complexity"] = case.get("complexity")
    if args.mode == "natural":
        from narrow_nav.dataset.outcome_labels import run_labelled_natural_episode

        run = run_labelled_natural_episode(case, repo=ROOT, backend_id=backend,
                                           reaction_class=args.reaction_class, keep_trajectory=True)
        ref = run.pop("reference")
        traj = {"time_s": ref.time_ns / 1e9, "robot_xy": ref.robot_xy, "human_xy": ref.human_xy,
                "cmd_vy": ref.cmd_vy}
        summary["run"] = run
        summary["anchors"] = _anchors(case, traj, run["goal_tolerance_m"])
    else:
        from narrow_nav.dataset.human_lanes import free_space_polygon
        from narrow_nav.dataset.witness_replay import (
            run_witness_replay,
            witness_positions,
        )

        polygon = free_space_polygon(geometry["free_space_polygon_world_m"])
        run = run_witness_replay(case, repo=ROOT, backend_id=backend, goal_tolerance_m=goal_tol,
                                 polygon=polygon, keep_trajectory=True)
        raw = run.pop("trajectory")
        ids = sorted(raw["human_xy"])
        traj = {"time_s": raw["time_s"], "robot_xy": raw["robot_xy"],
                "human_xy": np.stack([raw["human_xy"][h] for h in ids], axis=1) if ids else np.zeros((len(raw["time_s"]), 0, 2))}
        summary["run"] = run
        witness_xy = np.asarray(witness_positions(case, run["witness"]))
    np.savez_compressed(out / "trajectory.npz", **traj)
    _plots(out, case, geometry, traj, witness_xy)
    (out / "summary.json").write_text(json.dumps(summary, indent=1, default=str) + "\n")
    print(json.dumps({"out": str(out), "files": sorted(p.name for p in out.iterdir()),
                      "run": {k: v for k, v in summary["run"].items() if k in (
                          "end_reason", "ok", "mppi_hard", "mppi_hard_reason", "mppi_hard_reasons", "guard_blocked_max",
                          "max_deviation_from_witness_m", "human_min_wall_centre_m")}}, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
