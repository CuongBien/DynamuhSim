"""D18-SPLIT: does the SFM backend run cleanly on every scenario card x width?

The register keeps ``SFM`` as the held-out OOD backend "pending verification". This
diagnostic runs the natural closed-loop MPPI episode (the same runtime the dataset uses,
``action_branching._build_closed_loop_runtime``) with ``sfm_jupedsim`` on every case of the
local P1 catalog (6 cards x 6 widths, OT with 3 interactions, plus the ND counterexample)
and every cooperation class H1-H3, from reset to the case timeout.

Per episode it records only infrastructure / simulator evidence, never a pass/fail of the
robot task:

* exception (type, message) raised by load/reset/step, engine status and end reason;
* provenance: MJCF sources that differ from the qualified catalog case. Reported per
  episode but kept out of the SFM verdict: a stale catalog affects every backend alike;
* non-finite ground truth (core types reject NaN/inf, so this shows up as an exception);
* human penetration: minimum ``human_wall_m`` / ``human_human_m`` clearance, judged with
  the P5 data-validity rule (``< -1e-4 m`` is ``QUARANTINE_PHYSICS_ANOMALY``);
* solver contact kinds, including kinds outside the five known ones;
* largest per-tick planar displacement of the robot and of each human, with the implied
  speed, as teleport evidence (the register has no teleport threshold; reported only).

Robot contact / timeout are mission outcomes, kept and only counted.

Usage (native runtime)::

    env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
        runs/native_runtime/venv/bin/python -B scripts/diagnostics/d18_sfm_stability.py \
        --out runs/d18_sfm_stability/result.json --workers 8
"""

from __future__ import annotations

import argparse
import json
import platform
import subprocess
import sys
import traceback
from concurrent.futures import ProcessPoolExecutor
from math import hypot, isfinite
from multiprocessing import get_context
from pathlib import Path
from time import perf_counter
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT)]

BACKEND = "sfm_jupedsim"
CLASSES = ("H1", "H2", "H3")
EPISODE_SEED_BASE = 918_000
MPPI_SEED_BASE = 1_918_000
# P5 data-validity rule (p5_protocol.evaluate_p5_episode): overlap below -1e-4 m.
OVERLAP_TOL_M = -1e-4
KNOWN_CONTACTS = (
    "robot_wall",
    "robot_static_obstacle",
    "robot_human",
    "human_wall",
    "human_human",
)


def _run_one(job: tuple[int, str, str, bool]) -> dict[str, Any]:
    index, case_id, h_class, include_depth = job
    import narrow_nav.dataset.action_branching as ab
    from narrow_nav.core.actions import RobotAction
    from narrow_nav.navigation import load_mppi_baseline_config
    from tests.simulation.test_action_branching_09_09 import (
        MPPI_CFG_PATH,
        _build_branch_sim_cfg,
        _get_case,
    )

    case = _get_case(case_id)
    out: dict[str, Any] = {
        "case_id": case_id,
        "scenario_card_id": case["scenario_card_id"],
        "interaction": case["interaction"],
        "width_m": case["corridor_geometry"]["corridor_width_m"],
        "people_count": case["people_count"],
        "reaction_class": h_class,
        "backend": BACKEND,
        "episode_seed": EPISODE_SEED_BASE + index,
        "mppi_seed": MPPI_SEED_BASE + index,
        "include_depth": include_depth,
        "timeout_s": case["timeout_s"],
    }
    started = perf_counter()
    ticks = 0
    clearance_min = {k: None for k in ("robot_wall_m", "robot_human_m", "human_wall_m", "human_human_m")}
    contacts: dict[str, int] = {}
    max_step = {"robot": 0.0}
    non_finite = 0
    rt = None
    try:
        mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
        sim_cfg = _build_branch_sim_cfg(
            case,
            backend_id=BACKEND,
            episode_seed=out["episode_seed"],
            reaction_class=h_class,
            include_depth=include_depth,
            duration_ns=round(case["timeout_s"] * 1e9),
        )
        rt = ab._build_closed_loop_runtime(
            sim_cfg,
            ep_id=f"d18_sfm_{index}",
            mppi_cfg=mppi_cfg,
            mppi_seed=out["mppi_seed"],
            human_backend_id=BACKEND,
            include_depth=include_depth,
        )
        compiled = dict(rt.world.source_sha256)
        out["mjcf_sources_differing_from_catalog"] = sorted(
            k
            for k in set(compiled) | set(case["mjcf_sources_sha256"])
            if compiled.get(k) != case["mjcf_sources_sha256"].get(k)
        )
        rt.engine.load(sim_cfg)
        obs = rt.engine.reset(seed=out["episode_seed"])
        rt.sync.ingest_observation(obs)
        truth = rt.engine.get_ground_truth()
        last = {"robot": (truth.robot.pose.x, truth.robot.pose.y)}
        last.update({h.entity_id: (h.pose.x, h.pose.y) for h in truth.humans})
        past: list[Any] = []
        max_ticks = 2 + round(case["timeout_s"] / mppi_cfg.control_dt_s)
        for tick in range(max_ticks):
            t_ns = obs.stamp.timestamp.time_ns
            view = rt.reader.build_view(t_ns, tick=tick, past_actions=past)
            plan = rt.controller.plan(view)
            res = rt.engine.step(
                RobotAction(
                    entity_id=truth.robot.entity_id,
                    velocity=plan.cmd_filtered,
                    timestamp=truth.stamp.timestamp,
                )
            )
            end_ns = res.observation.stamp.timestamp.time_ns
            lim = res.limited.robot.velocity
            past.append(ab.ActionSubtick(t_ns, end_ns, lim.linear_x, lim.linear_y, lim.angular_z))
            rt.sync.ingest_samples(res.sensor_samples)
            obs, truth = res.observation, res.ground_truth
            ticks += 1
            now = {"robot": (truth.robot.pose.x, truth.robot.pose.y)}
            now.update({h.entity_id: (h.pose.x, h.pose.y) for h in truth.humans})
            for key, xy in now.items():
                if not all(isfinite(v) for v in xy):
                    non_finite += 1
                    continue
                if key in last:
                    step = hypot(xy[0] - last[key][0], xy[1] - last[key][1])
                    max_step[key] = max(max_step.get(key, 0.0), step)
            last = now
            clearance = res.clearance if res.clearance is not None else rt.engine.get_clearance()
            for name, lowest in list(clearance_min.items()):
                value = getattr(clearance, name)
                if value is not None and (lowest is None or value < lowest):
                    clearance_min[name] = float(value)
            for event in res.contacts:
                kind = str(getattr(event, "kind", "unknown"))
                contacts[kind] = contacts.get(kind, 0) + 1
            if res.terminated or res.truncated:
                break
        meta = rt.engine.get_metadata()
        out["status"] = str(meta.status)
        out["end_reason"] = str(meta.end_reason)
        out["exception"] = None
    except Exception as exc:  # noqa: BLE001 - any exception is infrastructure evidence
        out["status"] = "exception"
        out["end_reason"] = None
        out["exception"] = {
            "type": type(exc).__name__,
            "message": str(exc)[:500],
            "traceback_tail": traceback.format_exc().splitlines()[-6:],
        }
    finally:
        if rt is not None:
            try:
                rt.engine.close()
            except Exception as exc:  # noqa: BLE001
                out["close_error"] = f"{type(exc).__name__}: {exc}"
    dt_s = None
    try:
        from narrow_nav.navigation import load_mppi_baseline_config as _l
        from tests.simulation.test_action_branching_09_09 import MPPI_CFG_PATH as _p

        dt_s = float(_l(_p).control_dt_s)
    except Exception as exc:  # noqa: BLE001
        out["dt_error"] = f"{type(exc).__name__}: {exc}"
    out["ticks"] = ticks
    out["sim_time_s"] = None if dt_s is None else round(ticks * dt_s, 3)
    out["wall_s"] = round(perf_counter() - started, 2)
    out["clearance_min_m"] = clearance_min
    out["contacts"] = contacts
    out["unknown_contact_kinds"] = sorted(k for k in contacts if k not in KNOWN_CONTACTS)
    out["non_finite_positions"] = non_finite
    out["max_step_m"] = {k: round(v, 6) for k, v in max_step.items()}
    out["max_step_speed_mps"] = (
        None if dt_s is None else {k: round(v / dt_s, 4) for k, v in max_step.items()}
    )
    human_overlap = any(
        clearance_min[n] is not None and clearance_min[n] < OVERLAP_TOL_M
        for n in ("human_wall_m", "human_human_m")
    )
    infra_reasons = []
    if out["exception"] is not None:
        infra_reasons.append("exception")
    elif out["status"] not in ("terminated", "truncated"):
        infra_reasons.append(f"status:{out['status']}")
    if non_finite:
        infra_reasons.append("non_finite_position")
    if human_overlap:
        infra_reasons.append("human_penetration")
    if out["unknown_contact_kinds"]:
        infra_reasons.append("unclassified_solver_contact")
    out["infra_reasons"] = infra_reasons
    out["infra_clean"] = not infra_reasons
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--with-depth", action="store_true")
    parser.add_argument("--only", nargs="*", help="restrict to these case ids")
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit(f"{args.out} exists; refusing to overwrite")
    catalog = json.loads((ROOT / "runs/task_09_01_local/catalog.json").read_text(encoding="utf-8"))
    case_ids = [c["case_id"] for c in catalog["cases"]]
    if args.only:
        case_ids = [c for c in case_ids if c in set(args.only)]
    jobs = [
        (i, case_id, h, args.with_depth)
        for i, (case_id, h) in enumerate((c, h) for c in case_ids for h in CLASSES)
    ]
    started = perf_counter()
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=get_context("spawn")) as pool:
        results = list(pool.map(_run_one, jobs))
    head = subprocess.run(["git", "rev-parse", "HEAD"], check=False, cwd=ROOT, capture_output=True, text=True).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain"], check=False, cwd=ROOT, capture_output=True, text=True).stdout.strip())
    summary = {
        "episodes": len(results),
        "infra_clean": sum(r["infra_clean"] for r in results),
        "infra_reasons": {},
        "status": {},
        "end_reason": {},
        "min_human_wall_m": min(
            (r["clearance_min_m"]["human_wall_m"] for r in results if r["clearance_min_m"]["human_wall_m"] is not None),
            default=None,
        ),
        "min_human_human_m": min(
            (r["clearance_min_m"]["human_human_m"] for r in results if r["clearance_min_m"]["human_human_m"] is not None),
            default=None,
        ),
        "max_human_step_speed_mps": max(
            (v for r in results if r["max_step_speed_mps"] for k, v in r["max_step_speed_mps"].items() if k != "robot"),
            default=None,
        ),
        "max_robot_step_speed_mps": max(
            (r["max_step_speed_mps"]["robot"] for r in results if r["max_step_speed_mps"]),
            default=None,
        ),
    }
    for r in results:
        for reason in r["infra_reasons"]:
            summary["infra_reasons"][reason] = summary["infra_reasons"].get(reason, 0) + 1
        summary["status"][r["status"]] = summary["status"].get(r["status"], 0) + 1
        summary["end_reason"][str(r["end_reason"])] = summary["end_reason"].get(str(r["end_reason"]), 0) + 1
    payload = {
        "diagnostic": "d18_sfm_stability",
        "provenance": {
            "git_head": head,
            "git_dirty": dirty,
            "python": platform.python_version(),
            "catalog_sha256": catalog["catalog_sha256"],
            "workers": args.workers,
            "wall_s": round(perf_counter() - started, 1),
        },
        "summary": summary,
        "episodes": results,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=1, sort_keys=True), encoding="utf-8")
    print(json.dumps(summary, indent=1, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
