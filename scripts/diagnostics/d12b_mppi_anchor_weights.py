"""D12B (P3) verification: what the anchor MPPI plan offers as a candidate set for branch 4a.

Report-only diagnostic. Runs the natural closed-loop branch of the 09.09 fixtures through
the public ``execute_branch_family`` API, captures the MPPI plan computed exactly at the
anchor and summarises its candidate set: sample count, importance weights, effective sample
size, weight on the structured candidates (0-6) and the warm-start nominal (7), weight mass
on infeasible samples, and the distance between ``selected_control_sequence`` and the
nearest sample. It changes nothing in the planner or the branching code.

Usage (repo root, native runtime):

    env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
        runs/native_runtime/venv/bin/python -B scripts/diagnostics/d12b_mppi_anchor_weights.py
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT)]

import narrow_nav.dataset.action_branching as ab
from narrow_nav.dataset.action_branching import (
    load_action_branching_config,
    make_natural_closed_loop_spec,
)
from narrow_nav.navigation import MPPIBaselineController, load_mppi_baseline_config

# Reuse the 09.09 fixture builder so the scenes match T03/T09.
from tests.simulation.test_action_branching_09_09 import (
    BRANCH_CFG_PATH,
    MPPI_CFG_PATH,
    _build_branch_sim_cfg,
    _get_case,
)

CASES = (("fa_head_on_w120", "H2", 90903), ("fa_head_on_w210", "H1", 90911))
ANCHORS_NS = (2_000_000_000, 2_500_000_000, 3_000_000_000, 3_500_000_000)
STRUCTURED = 7  # samples 0..6 are fixed structured candidates, sample 7 the warm-start nominal


def _anchor_plan(case_id: str, reaction: str, seed: int, anchor_ns: int) -> Any:
    captured: dict[str, Any] = {}
    real_plan = MPPIBaselineController.plan

    def plan(self: Any, view: Any) -> Any:
        res = real_plan(self, view)
        if int(res.planning_timestamp_ns) == anchor_ns:
            captured["plan"] = res
        return res

    sim_cfg = _build_branch_sim_cfg(
        _get_case(case_id),
        backend_id="orca",
        episode_seed=seed,
        reaction_class=reaction,
        variant="steady",
        include_depth=False,
    )
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(MPPIBaselineController, "plan", plan)
        ab.execute_branch_family(
            sim_cfg,
            branch_family_id="d12b_weights_probe",
            split="train",
            episode_seed=seed,
            mppi_seed=100000 + seed,
            anchor_time_ns=anchor_ns,
            human_backend_id="orca",
            mppi_cfg=load_mppi_baseline_config(MPPI_CFG_PATH),
            branch_cfg=load_action_branching_config(BRANCH_CFG_PATH),
            branch_specs=[make_natural_closed_loop_spec()],
            include_depth=False,
        )
    return captured["plan"]


def _summary(case_id: str, anchor_ns: int, p: Any) -> dict[str, Any]:
    w = np.asarray(p.candidate_weights, dtype=np.float64)
    su = np.asarray(p.sampled_controls, dtype=np.float64)
    sel = np.asarray(p.selected_control_sequence, dtype=np.float64)
    feas = np.asarray(p.action_feasibility_mask, dtype=bool)
    dist = np.sqrt(((su - sel[None]) ** 2).sum(axis=(1, 2)))
    order = np.argsort(-w, kind="stable")
    return {
        "case": case_id,
        "anchor_time_ns": anchor_ns,
        "num_samples": int(w.size),
        "sampled_controls_shape": list(su.shape),
        "model_dt_s": float(p.model_dt_s),
        "iteration_count": int(p.iteration_count),
        "weight_sum": float(w.sum()),
        "max_weight": float(w[order[0]]),
        "argmax_weight_index": int(order[0]),
        "second_weight": float(w[order[1]]),
        "top5_indices": order[:5].tolist(),
        "top5_weights": [float(x) for x in w[order[:5]]],
        "effective_sample_size": float(1.0 / np.sum(w**2)),
        "samples_weight_gt_1e-3": int((w > 1e-3).sum()),
        "structured_0_6_weight": float(w[:STRUCTURED].sum()),
        "nominal_7_weight": float(w[STRUCTURED]),
        "feasible_samples": int(feas.sum()),
        "infeasible_weight_mass": float(w[~feas].sum()),
        "selected_equals_optimized": bool(np.array_equal(sel, np.asarray(p.optimized_controls))),
        "nearest_sample_to_selected_index": int(dist.argmin()),
        "nearest_sample_to_selected_l2": float(dist.min()),
        "safety_override": bool(p.safety_override),
        "safety_override_reason": p.safety_override_reason,
        "planning_status": p.planning_status,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--out",
        type=Path,
        default=ROOT / "runs" / "task_d12b_local" / "evidence" / "d12b_mppi_anchor_weights.json",
    )
    args = parser.parse_args()
    rows = []
    for case_id, reaction, seed in CASES:
        for anchor_ns in ANCHORS_NS:
            rows.append(_summary(case_id, anchor_ns, _anchor_plan(case_id, reaction, seed, anchor_ns)))
            print(json.dumps(rows[-1]), flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
