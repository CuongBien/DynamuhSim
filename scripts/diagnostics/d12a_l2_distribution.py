"""D12A-07: per-step applied-vs-proposed L2 distribution of scripted action branches.

Report-only diagnostic. Runs native MuJoCo branch families through the public
``execute_branch_family`` API on the 09.09 fixtures, writes one CSV row per valid 10 Hz step
and a JSON summary. It never changes ``applied_match_tolerance_l2``; the threshold sweep only
counts how many steps a given value would mask.

Usage (repo root, native runtime):

    env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
        runs/native_runtime/venv/bin/python -B scripts/diagnostics/d12a_l2_distribution.py

Columns: scenario, anchor_time_ns, profile, k, l2, abs_err_vx, abs_err_vy, abs_err_wz,
shield, shield_subticks, matched, step_class. ``step_class`` is ``shield`` when the observable
shield acted on any subtick, else ``exact`` (both 50 ms limited commands equal the proposal),
``staircase`` (only the second subtick reaches the proposal) or ``ramp`` (the proposal is not
reached by the end of the 100 ms interval).
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT)]

from narrow_nav.dataset.action_branching import (
    execute_branch_family,
    load_action_branching_config,
    make_scripted_candidate_plan,
)
from narrow_nav.navigation import load_mppi_baseline_config

# The fixture builder lives with the 09.09 native gate; reuse it so the diagnostic runs the
# exact same scenes as T03/T07.
from tests.simulation.test_action_branching_09_09 import (
    BRANCH_CFG_PATH,
    MPPI_CFG_PATH,
    _build_branch_sim_cfg,
    _get_case,
)

# (case_id, reaction class, episode seed) as in the 09.09 tests and the 2026-12-05 D12a sweep.
SCENARIOS = {
    "fa_head_on_w120_H2": ("fa_head_on_w120", "H2", 90903),
    "fa_head_on_w210_H1": ("fa_head_on_w210", "H1", 90902),
    "nd_doorway_wait_w090_H1": ("nd_doorway_wait_w090", "H1", 90909),
}
DEFAULT_ANCHORS_NS = (2_000_000_000, 2_500_000_000, 3_000_000_000, 3_500_000_000)
SWEEP = tuple(round(0.01 * i, 2) for i in range(1, 21))  # 0.01 ... 0.20
CURRENT_TOLERANCE = 0.05
EXACT_TOL = 1e-12
COLUMNS = (
    "scenario",
    "anchor_time_ns",
    "profile",
    "k",
    "l2",
    "abs_err_vx",
    "abs_err_vy",
    "abs_err_wz",
    "shield",
    "shield_subticks",
    "matched",
    "step_class",
)


def _step_class(shield: bool, req: np.ndarray, lim: np.ndarray, k: int) -> str:
    if shield:
        return "shield"
    first = bool(np.max(np.abs(lim[2 * k] - req[2 * k])) <= EXACT_TOL)
    second = bool(np.max(np.abs(lim[2 * k + 1] - req[2 * k + 1])) <= EXACT_TOL)
    if first and second:
        return "exact"
    return "staircase" if second else "ramp"


def _rows_for_branch(scenario: str, b: dict[str, Any]) -> list[dict[str, Any]]:
    f10 = b["future_10hz"]
    nat = b["post_native_50ms"]
    req, lim = nat["requested"], nat["limited"]
    ov = np.asarray(nat["safety_override_mask"], dtype=bool)
    prop = f10["proposed_candidate_10hz"]
    rows = []
    for k in np.flatnonzero(f10["valid_horizon_mask"]):
        k = int(k)
        diff = f10["applied_limited_10hz"][k] - prop[k]
        l2 = float(f10["applied_vs_proposed_l2_10hz"][k])
        if l2 != float(np.linalg.norm(diff)):
            raise RuntimeError(f"stored L2 differs from recomputed L2 at {b['branch_name']} k={k}")
        shield = bool(f10["safety_intervened_10hz_mask"][k])
        rows.append(
            {
                "scenario": scenario,
                "anchor_time_ns": int(b["anchor_time_ns"]),
                "profile": b["branch_name"],
                "k": k,
                "l2": l2,
                "abs_err_vx": float(f10["applied_vs_proposed_abs_err_10hz"][k, 0]),
                "abs_err_vy": float(f10["applied_vs_proposed_abs_err_10hz"][k, 1]),
                "abs_err_wz": float(f10["applied_vs_proposed_abs_err_10hz"][k, 2]),
                "shield": int(shield),
                "shield_subticks": int(ov[2 * k]) + int(ov[2 * k + 1]),
                "matched": int(bool(f10["applied_matches_candidate_mask"][k])),
                "step_class": _step_class(shield, req, lim, k),
            }
        )
    return rows


def _percentiles(x: np.ndarray) -> dict[str, float | None]:
    if x.size == 0:
        return dict.fromkeys(("min", "p25", "p50", "p75", "p90", "p95", "p99", "max"))
    q = np.percentile(x, [0, 25, 50, 75, 90, 95, 99, 100])
    keys = ("min", "p25", "p50", "p75", "p90", "p95", "p99", "max")
    return {key: float(v) for key, v in zip(keys, q, strict=True)}


def summarize(rows: list[dict[str, Any]]) -> dict[str, Any]:
    l2 = np.array([r["l2"] for r in rows])
    shield = np.array([r["shield"] for r in rows], dtype=bool)
    cls = np.array([r["step_class"] for r in rows])
    free = ~shield
    l2_free = l2[free]
    sweep = []
    for tau in SWEEP:
        limiter_masked = int(np.sum(free & (l2 > tau)))
        sweep.append(
            {
                "tolerance_l2": tau,
                "masked_total": int(shield.sum()) + limiter_masked,
                "masked_by_shield": int(shield.sum()),
                "masked_by_limiter": limiter_masked,
            }
        )
    by_class = {}
    for c in ("exact", "staircase", "ramp"):
        v = l2[cls == c]
        by_class[c] = {
            "count": int(v.size),
            "l2_min": float(v.min()) if v.size else None,
            "l2_max": float(v.max()) if v.size else None,
            "kept_at_0_05": int(np.sum(v <= CURRENT_TOLERANCE)),
        }
    st_max = by_class["staircase"]["l2_max"]
    ramp_min = by_class["ramp"]["l2_min"]
    below = l2_free[l2_free <= CURRENT_TOLERANCE]
    above = l2_free[l2_free > CURRENT_TOLERANCE]
    at = next(s for s in sweep if s["tolerance_l2"] == CURRENT_TOLERANCE)
    masked = at["masked_total"]
    profiles = sorted({r["profile"] for r in rows})
    per_profile = {}
    for p in profiles:
        sel = np.array([r["profile"] == p for r in rows])
        per_profile[p] = {
            "steps": int(sel.sum()),
            "shield": int(np.sum(sel & shield)),
            "limiter_masked_at_0_05": int(np.sum(sel & free & (l2 > CURRENT_TOLERANCE))),
        }
    return {
        "valid_steps": len(rows),
        "shield_steps": int(shield.sum()),
        "non_shield_steps": int(free.sum()),
        "non_shield_l2_zero_steps": int(np.sum(l2_free == 0.0)),
        "non_shield_l2_percentiles": _percentiles(l2_free),
        "non_shield_nonzero_l2_percentiles": _percentiles(l2_free[l2_free > 0.0]),
        "threshold_sweep": sweep,
        "at_current_tolerance": {
            "tolerance_l2": CURRENT_TOLERANCE,
            "masked_total": masked,
            "masked_by_shield": at["masked_by_shield"],
            "masked_by_limiter": at["masked_by_limiter"],
            "shield_share_of_masked": at["masked_by_shield"] / masked if masked else None,
            "limiter_share_of_masked": at["masked_by_limiter"] / masked if masked else None,
        },
        "step_classes": by_class,
        "gap_check": {
            "staircase_l2_max": st_max,
            "ramp_l2_min": ramp_min,
            "clusters_separated": (
                st_max is not None and ramp_min is not None and st_max < ramp_min
            ),
            "tolerance_in_gap": (
                st_max is not None
                and ramp_min is not None
                and st_max < CURRENT_TOLERANCE < ramp_min
            ),
            "nearest_non_shield_l2_at_or_below_0_05": float(below.max()) if below.size else None,
            "nearest_non_shield_l2_above_0_05": float(above.min()) if above.size else None,
            "misclassified_at_0_05": int(
                np.sum((cls == "staircase") & (l2 > CURRENT_TOLERANCE))
                + np.sum((cls == "ramp") & (l2 <= CURRENT_TOLERANCE))
            ),
        },
        "per_profile": per_profile,
    }


def _drive_limits(mppi_cfg: Any) -> dict[str, Any]:
    d = mppi_cfg.to_drive_profile()
    dt = mppi_cfg.control_dt_s
    return {
        "source": "MPPIBaselineConfig.to_drive_profile() (same values as configs/robots/mecanum_robot.yaml)",
        "limit_rule": (
            "linear speed clamped on hypot(vx, vy); |wz| clamped; one common fraction "
            "min(b_lin/hypot(dvx, dvy), b_ang/|dwz|) scales all three axes"
        ),
        "per_axis_clipping": False,
        "max_linear_speed_mps": d.max_linear_speed_mps,
        "max_angular_speed_radps": d.max_angular_speed_radps,
        "max_linear_acceleration_mps2": d.max_linear_acceleration_mps2,
        "max_angular_acceleration_radps2": d.max_angular_acceleration_radps2,
        "wheel_speed_limit_radps": d.wheel_speed_limit_radps,
        "control_dt_s": dt,
        "linear_budget_per_subtick_mps": d.max_linear_acceleration_mps2 * dt,
        "angular_budget_per_subtick_radps": d.max_angular_acceleration_radps2 * dt,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--output-dir", type=Path, default=ROOT / "runs" / "task_d12a_local" / "l2_distribution")
    ap.add_argument("--scenarios", default=",".join(SCENARIOS))
    ap.add_argument("--anchors-ns", default=",".join(str(a) for a in DEFAULT_ANCHORS_NS))
    args = ap.parse_args(argv)

    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    profiles = tuple(branch_cfg.scripted_profiles)
    anchors = tuple(int(a) for a in args.anchors_ns.split(","))
    names = args.scenarios.split(",")
    args.output_dir.mkdir(parents=True, exist_ok=True)

    t0 = time.time()
    rows: list[dict[str, Any]] = []
    valid_total = 0
    branch_count = 0
    families = []
    for sname in names:
        case_id, rclass, seed = SCENARIOS[sname]
        sim_cfg = _build_branch_sim_cfg(
            _get_case(case_id),
            backend_id="orca",
            episode_seed=seed,
            reaction_class=rclass,
            variant="steady",
            include_depth=False,
        )
        for anchor in anchors:
            fam = execute_branch_family(
                sim_cfg,
                branch_family_id=f"d12a07_{sname.lower()}_{anchor}",
                split="train",
                episode_seed=seed,
                mppi_seed=100000 + seed,
                anchor_time_ns=anchor,
                human_backend_id="orca",
                mppi_cfg=mppi_cfg,
                branch_cfg=branch_cfg,
                branch_specs=[make_scripted_candidate_plan(p, branch_cfg) for p in profiles],
                include_depth=False,
            )
            for b in fam["branches"]:
                rows.extend(_rows_for_branch(sname, b))
                valid_total += int(b["future_10hz"]["valid_step_count"])
                branch_count += 1
            families.append(
                {"scenario": sname, "anchor_time_ns": anchor, "prefix_sha256": fam["prefix_overall_sha256"]}
            )
            print(f"{sname} anchor={anchor / 1e9:.1f}s rows={len(rows)} t={time.time() - t0:.0f}s", flush=True)

    csv_path = args.output_dir / "d12a_l2_steps.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=COLUMNS)
        w.writeheader()
        for r in rows:
            w.writerow({**r, "l2": repr(r["l2"]), "abs_err_vx": repr(r["abs_err_vx"]),
                        "abs_err_vy": repr(r["abs_err_vy"]), "abs_err_wz": repr(r["abs_err_wz"])})
    head = subprocess.run(["git", "rev-parse", "HEAD"], check=False, cwd=ROOT, capture_output=True, text=True).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain"], check=False, cwd=ROOT, capture_output=True, text=True).stdout.strip())
    summary = {
        "git_head": head,
        "git_dirty": dirty,
        "branching_config_sha256": branch_cfg.config_sha256,
        "applied_match_tolerance_l2_in_config": branch_cfg.applied_match_tolerance_l2,
        "scenarios": names,
        "anchors_ns": list(anchors),
        "profiles": list(profiles),
        "families": families,
        "branches": branch_count,
        "valid_steps_from_branches": valid_total,
        "csv_rows": len(rows),
        "csv_sha256": hashlib.sha256(csv_path.read_bytes()).hexdigest(),
        "drive_limits": _drive_limits(mppi_cfg),
        "elapsed_s": round(time.time() - t0, 1),
        **summarize(rows),
    }
    (args.output_dir / "d12a_l2_summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(f"rows={len(rows)} valid_steps={valid_total} -> {csv_path}")
    return 0 if len(rows) == valid_total else 1


if __name__ == "__main__":
    raise SystemExit(main())
