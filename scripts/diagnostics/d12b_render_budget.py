"""D12B (P4) diagnostic: does skipping future RGB on intervention branches change labels or cost?

Report-only. Runs one branch family twice on the same anchor, with depth enabled:

* ``full``: every sensor rendered, as in production.
* ``rgb_off_post_anchor``: on intervention branches only, the RGB render pass of the D435i
  capture is skipped for captures strictly after the anchor. The runtime contract requires a
  paired RGB image on every depth sample (``lifecycle.py``: ``invalid D435i capture pair``),
  so the skipped pass returns an all-zero placeholder of the right shape, never rendered and
  never written anywhere. LiDAR, depth, IMU,
  encoders and odometry, which feed the observable shield and the human tracker, are
  unchanged. The natural closed-loop branch keeps the full render.

The gate is applied with ``pytest.MonkeyPatch`` around the adapter's capture objects, so no
product code changes. The script compares every label field bit for bit (``future_10hz``,
the M1 target, masks, the 50 ms command logs, end reason, prefix fingerprint) and records
per-branch wall time plus the time spent in the RGB pass, the depth pass and the depth
payload construction.

Usage (repo root, native runtime):

    env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
        runs/native_runtime/venv/bin/python -B scripts/diagnostics/d12b_render_budget.py
"""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Callable
from pathlib import Path
from time import perf_counter
from typing import Any

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT)]

import narrow_nav.dataset.action_branching as ab
import narrow_nav.simulation.mujoco.depth_camera as dc
from narrow_nav.core.observations import RgbImage
from narrow_nav.dataset.action_branching import (
    load_action_branching_config,
    make_natural_closed_loop_spec,
    make_scripted_candidate_plan,
)
from narrow_nav.navigation import load_mppi_baseline_config

# Reuse the 09.09 fixture builder so the scene matches T03.
from tests.simulation.test_action_branching_09_09 import (
    BRANCH_CFG_PATH,
    MPPI_CFG_PATH,
    _build_branch_sim_cfg,
    _get_case,
)

ANCHOR_NS = 2_000_000_000
SEED = 90903
# K = 4 set of the P3 fixture: natural, advance, stop and the 4b alternative it selected.
SCRIPTED = ("scripted_advance", "scripted_stop", "scripted_lateral_left")
MODES = ("full", "rgb_off_post_anchor")
TIMERS = ("rgb_pass_s", "depth_pass_s", "depth_payload_s")


def _timed(fn: Callable[..., Any], state: dict[str, Any], key: str) -> Callable[..., Any]:
    def wrapper(*args: Any, **kwargs: Any) -> Any:
        t0 = perf_counter()
        try:
            return fn(*args, **kwargs)
        finally:
            name = state["branch"]
            if name is not None:
                state["timers"][name][key] += perf_counter() - t0

    return wrapper


def _run(mode: str) -> tuple[dict[str, Any], dict[str, dict[str, float]], dict[str, int]]:
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    specs = [make_natural_closed_loop_spec()] + [
        make_scripted_candidate_plan(name, cfg) for name in SCRIPTED
    ]
    interventional = {s.branch_name for s in specs if s.data_regime != "observational_natural_closed_loop"}
    state: dict[str, Any] = {"branch": None, "skip_rgb": False, "timers": {}, "rgb_none": {}}

    real_single = ab._execute_single_branch_from_reset
    real_capture = dc.D435iCapture.capture
    real_rgb = dc.DepthCamera.capture_rgb

    def single(*args: Any, candidate_spec: Any, **kwargs: Any) -> dict[str, Any]:
        name = candidate_spec.branch_name
        state["branch"] = name
        state["timers"][name] = dict.fromkeys(TIMERS, 0.0)
        state["rgb_none"][name] = 0
        t0 = perf_counter()
        try:
            return real_single(*args, candidate_spec=candidate_spec, **kwargs)
        finally:
            state["timers"][name]["branch_total_s"] = perf_counter() - t0
            state["branch"] = None

    def capture(self: Any, model: Any, data: Any, time_ns: int) -> Any:
        state["skip_rgb"] = (
            mode == "rgb_off_post_anchor"
            and state["branch"] in interventional
            and time_ns > ANCHOR_NS
        )
        try:
            return real_capture(self, model, data, time_ns)
        finally:
            state["skip_rgb"] = False

    def capture_rgb(self: Any, *args: Any, **kwargs: Any) -> Any:
        if state["skip_rgb"]:
            state["rgb_none"][state["branch"]] += 1
            return RgbImage(self.width, self.height, bytes(self.width * self.height * 3))
        return real_rgb(self, *args, **kwargs)

    sim_cfg = _build_branch_sim_cfg(
        _get_case("fa_head_on_w120"),
        backend_id="orca",
        episode_seed=SEED,
        reaction_class="H2",
        variant="steady",
        include_depth=True,
    )
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(ab, "_execute_single_branch_from_reset", single)
        mp.setattr(dc.D435iCapture, "capture", capture)
        mp.setattr(dc.DepthCamera, "capture_rgb", _timed(capture_rgb, state, "rgb_pass_s"))
        mp.setattr(dc.DepthCamera, "capture", _timed(dc.DepthCamera.capture, state, "depth_pass_s"))
        mp.setattr(dc, "_payload", _timed(dc._payload, state, "depth_payload_s"))
        fam = ab.execute_branch_family(
            sim_cfg,
            branch_family_id=f"fam_d12b_render_{mode}",
            split="train",
            episode_seed=SEED,
            mppi_seed=100000 + SEED,
            anchor_time_ns=ANCHOR_NS,
            human_backend_id="orca",
            mppi_cfg=load_mppi_baseline_config(MPPI_CFG_PATH),
            branch_cfg=cfg,
            branch_specs=specs,
            include_depth=True,
        )
    return fam, state["timers"], state["rgb_none"]


def _array_equal(a: Any, b: Any) -> bool:
    x, y = np.asarray(a), np.asarray(b)
    return x.dtype == y.dtype and x.shape == y.shape and x.tobytes() == y.tobytes()


def _diff(a: Any, b: Any, path: str, out: list[str]) -> None:
    if isinstance(a, dict) and isinstance(b, dict):
        for key in sorted(set(a) | set(b)):
            if key not in a or key not in b:
                out.append(f"{path}.{key} (missing)")
            else:
                _diff(a[key], b[key], f"{path}.{key}", out)
    elif isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
        if not _array_equal(a, b):
            out.append(path)
    elif isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        if len(a) != len(b):
            out.append(f"{path} (length)")
        else:
            for i, (x, y) in enumerate(zip(a, b, strict=True)):
                _diff(x, y, f"{path}[{i}]", out)
    elif isinstance(a, float) and isinstance(b, float):
        if np.float64(a).tobytes() != np.float64(b).tobytes():
            out.append(path)
    elif a != b:
        out.append(path)


LABEL_KEYS = ("future_10hz", "post_native_50ms", "valid_step_count", "end_reason", "status", "last_valid_tick", "prefix_fingerprint", "depth_samples_total")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--out",
        type=Path,
        default=ROOT / "runs" / "task_d12b_local" / "evidence" / "d12b_render_budget.json",
    )
    args = parser.parse_args()
    runs = {mode: _run(mode) for mode in MODES}
    full, gated = runs["full"][0], runs["rgb_off_post_anchor"][0]
    branches = []
    for bf, bg in zip(full["branches"], gated["branches"], strict=True):
        name = bf["branch_name"]
        label_diffs: list[str] = []
        for key in LABEL_KEYS:
            _diff(bf.get(key), bg.get(key), key, label_diffs)
        other_diffs: list[str] = []
        for key in sorted(set(bf) - set(LABEL_KEYS)):
            if key in ("branch_family_id", "split_group_id", "episode_id", "executed_branch_id"):
                continue
            _diff(bf.get(key), bg.get(key), key, other_diffs)
        branches.append(
            {
                "branch_name": name,
                "data_regime": bf["data_regime"],
                "label_fields_bit_exact": not label_diffs,
                "label_field_diffs": label_diffs,
                "other_field_diffs": other_diffs,
                "rgb_placeholder_samples": {m: runs[m][2][name] for m in MODES},
                "timing_s": {m: {k: round(v, 3) for k, v in runs[m][1][name].items()} for m in MODES},
            }
        )
        print(json.dumps(branches[-1]), flush=True)
    summary = {
        "case": "fa_head_on_w120",
        "human_backend": "orca",
        "reaction_class": "H2",
        "episode_seed": SEED,
        "anchor_time_ns": ANCHOR_NS,
        "include_depth": True,
        "all_label_fields_bit_exact": all(b["label_fields_bit_exact"] for b in branches),
        "branches": branches,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"all_label_fields_bit_exact={summary['all_label_fields_bit_exact']}")
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
