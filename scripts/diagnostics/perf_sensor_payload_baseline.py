"""PERF-01 / PERF-03: SensorPayload validation cost and bit-exact "golden" record hashes.

Measurement only; it changes no product code. Runs one fixed branch family:
``fa_head_on_w120``, ORCA ``H2``, seed ``90903``, anchor ``2.0 s``, depth on, K = 4
(``natural_closed_loop_mppi``, ``scripted_advance``, ``scripted_stop``,
``scripted_lateral_left``; the same set as ``d12b_render_budget.py``, profile v1).

* Golden hashes: canonical SHA-256 of each whole branch record and of its
  ``prefix_fingerprint``, ``future_10hz`` and ``post_native_50ms`` (floats hashed by their
  IEEE-754 bits, arrays by dtype, shape and bytes). Every repetition must give the same
  hashes; the script fails otherwise.
* Timing, ``--runs`` repetitions each (default 3), medians reported:
  - ``timer`` runs: per-branch wall time and total time inside
    ``SensorPayload.__post_init__`` measured with ``perf_counter`` (low overhead);
  - ``cprofile`` runs: the same family under ``cProfile``; per-branch total and the
    cumulative time of ``SensorPayload.__post_init__`` (profiler overhead inflates both).
* Inventory: for every sensor sample built in the run, payload shape and the Python types of
  its values and mask elements.

Usage (repo root, native runtime):

    env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
        runs/native_runtime/venv/bin/python -B scripts/diagnostics/perf_sensor_payload_baseline.py \
        --out runs/perf_sensor_payload/baseline.json
"""

from __future__ import annotations

import argparse
import cProfile
import hashlib
import json
import platform
import pstats
import statistics
import struct
import subprocess
import sys
from pathlib import Path
from time import perf_counter
from typing import Any

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT)]

import narrow_nav.dataset.action_branching as ab
from narrow_nav.core.observations import SensorObservation, SensorPayload
from narrow_nav.dataset.action_branching import (
    load_action_branching_config,
    make_natural_closed_loop_spec,
    make_scripted_candidate_plan,
)
from narrow_nav.navigation import load_mppi_baseline_config

# Reuse the 09.09 fixture builder so the scene matches T03 and the render diagnostic.
from tests.simulation.test_action_branching_09_09 import (
    BRANCH_CFG_PATH,
    MPPI_CFG_PATH,
    _build_branch_sim_cfg,
    _get_case,
)

ANCHOR_NS = 2_000_000_000
SEED = 90903
SCRIPTED = ("scripted_advance", "scripted_stop", "scripted_lateral_left")
PARTS = ("prefix_fingerprint", "future_10hz", "post_native_50ms")


def _encode(obj: Any, h: Any) -> None:
    """Feed a canonical, type-tagged encoding of ``obj`` into hash ``h``."""
    if obj is None:
        h.update(b"N")
    elif isinstance(obj, (bool, np.bool_)):
        h.update(b"T" if obj else b"F")
    elif isinstance(obj, (int, np.integer)):
        h.update(b"I" + str(int(obj)).encode() + b";")
    elif isinstance(obj, (float, np.floating)):
        h.update(b"D" + struct.pack("<d", float(obj)))
    elif isinstance(obj, str):
        raw = obj.encode("utf-8")
        h.update(b"S" + str(len(raw)).encode() + b":" + raw)
    elif isinstance(obj, np.ndarray):
        h.update(b"A" + obj.dtype.str.encode() + str(obj.shape).encode())
        if obj.dtype == object:
            for item in obj.ravel():
                _encode(item, h)
        else:
            h.update(np.ascontiguousarray(obj).tobytes())
    elif isinstance(obj, dict):
        h.update(b"{" + str(len(obj)).encode() + b";")
        for key in sorted(obj, key=str):
            _encode(str(key), h)
            _encode(obj[key], h)
    elif isinstance(obj, (list, tuple)):
        h.update(b"[" + str(len(obj)).encode() + b";")
        for item in obj:
            _encode(item, h)
    else:
        raise TypeError(f"no canonical encoding for {type(obj).__name__}")


def canonical_sha256(obj: Any) -> str:
    h = hashlib.sha256()
    _encode(obj, h)
    return h.hexdigest()


def _record_hashes(fam: dict[str, Any]) -> dict[str, dict[str, str]]:
    out = {}
    for b in fam["branches"]:
        out[b["branch_name"]] = {
            "branch_record_sha256": canonical_sha256(b),
            **{f"{part}_sha256": canonical_sha256(b[part]) for part in PARTS},
        }
    return out


def _specs(cfg: Any) -> list[Any]:
    return [make_natural_closed_loop_spec()] + [
        make_scripted_candidate_plan(name, cfg) for name in SCRIPTED
    ]


def _run_family(mode: str, inventory: dict[str, Any] | None) -> tuple[dict[str, Any], dict[str, dict[str, float]]]:
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    sim_cfg = _build_branch_sim_cfg(
        _get_case("fa_head_on_w120"),
        backend_id="orca",
        episode_seed=SEED,
        reaction_class="H2",
        variant="steady",
        include_depth=True,
    )
    stats: dict[str, dict[str, float]] = {}
    state: dict[str, Any] = {"branch": None}
    real_single = ab._execute_single_branch_from_reset
    real_post = SensorPayload.__post_init__
    real_obs_post = SensorObservation.__post_init__

    def timed_post(self: SensorPayload) -> None:
        t0 = perf_counter()
        try:
            real_post(self)
        finally:
            name = state["branch"]
            if name is not None:
                stats[name]["post_init_s"] += perf_counter() - t0
                stats[name]["post_init_calls"] += 1

    def obs_post(self: SensorObservation) -> None:
        real_obs_post(self)
        if inventory is not None and self.payload is not None and self.sensor_id not in inventory:
            p = self.payload
            inventory[self.sensor_id] = {
                "shape": list(p.shape),
                "value_types": sorted({type(v).__name__ for v in p.values}),
                "mask": None
                if p.valid_mask is None
                else sorted({type(v).__name__ for v in p.valid_mask}),
            }

    def single(*args: Any, candidate_spec: Any, **kwargs: Any) -> dict[str, Any]:
        name = candidate_spec.branch_name
        state["branch"] = name
        stats[name] = {"post_init_s": 0.0, "post_init_calls": 0}
        profiler = cProfile.Profile() if mode == "cprofile" else None
        t0 = perf_counter()
        if profiler is not None:
            profiler.enable()
        try:
            return real_single(*args, candidate_spec=candidate_spec, **kwargs)
        finally:
            if profiler is not None:
                profiler.disable()
            stats[name]["branch_total_s"] = perf_counter() - t0
            if profiler is not None:
                ps = pstats.Stats(profiler)
                cum = [
                    v[3]
                    for k, v in ps.stats.items()  # type: ignore[attr-defined]
                    if k[2] == "__post_init__" and k[0].endswith("core/observations.py")
                    and k[1] == real_post.__code__.co_firstlineno
                ]
                stats[name]["post_init_s"] = float(sum(cum))
                stats[name]["post_init_calls"] = int(
                    sum(
                        v[1]
                        for k, v in ps.stats.items()  # type: ignore[attr-defined]
                        if k[2] == "__post_init__" and k[0].endswith("core/observations.py")
                        and k[1] == real_post.__code__.co_firstlineno
                    )
                )
            state["branch"] = None

    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(ab, "_execute_single_branch_from_reset", single)
        if mode == "timer":
            mp.setattr(SensorPayload, "__post_init__", timed_post)
        if inventory is not None:
            mp.setattr(SensorObservation, "__post_init__", obs_post)
        fam = ab.execute_branch_family(
            sim_cfg,
            branch_family_id="fam_perf_sensor_payload",
            split="train",
            episode_seed=SEED,
            mppi_seed=100000 + SEED,
            anchor_time_ns=ANCHOR_NS,
            human_backend_id="orca",
            mppi_cfg=load_mppi_baseline_config(MPPI_CFG_PATH),
            branch_cfg=cfg,
            branch_specs=_specs(cfg),
            include_depth=True,
        )
    return fam, stats


def _median_table(runs: list[dict[str, dict[str, float]]]) -> dict[str, dict[str, Any]]:
    out: dict[str, dict[str, Any]] = {}
    for name in runs[0]:
        row: dict[str, Any] = {}
        for key in ("branch_total_s", "post_init_s"):
            vals = [r[name][key] for r in runs]
            row[key] = {"median": round(statistics.median(vals), 4), "runs": [round(v, 4) for v in vals]}
        row["post_init_calls"] = runs[0][name]["post_init_calls"]
        row["post_init_share_of_branch"] = round(
            row["post_init_s"]["median"] / row["branch_total_s"]["median"], 4
        )
        out[name] = row
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--runs", type=int, default=3)
    args = parser.parse_args()

    inventory: dict[str, Any] = {}
    golden: dict[str, dict[str, str]] | None = None
    timing: dict[str, list[dict[str, dict[str, float]]]] = {"timer": [], "cprofile": []}
    for mode in ("timer", "cprofile"):
        for i in range(args.runs):
            fam, stats = _run_family(mode, inventory if not inventory else None)
            hashes = _record_hashes(fam)
            if golden is None:
                golden = hashes
            elif hashes != golden:
                raise SystemExit(f"non-deterministic records in {mode} run {i}: {hashes} != {golden}")
            timing[mode].append(stats)
            print(mode, i, {k: round(v["branch_total_s"], 2) for k, v in stats.items()}, flush=True)

    head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True, check=False)
    dirty = subprocess.run(["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True, check=False)
    obs_src = (ROOT / "src" / "narrow_nav" / "core" / "observations.py").read_bytes()
    result = {
        "fixture": {
            "case": "fa_head_on_w120",
            "human_backend": "orca",
            "reaction_class": "H2",
            "episode_seed": SEED,
            "mppi_seed": 100000 + SEED,
            "anchor_time_ns": ANCHOR_NS,
            "include_depth": True,
            "branches": ["natural_closed_loop_mppi", *SCRIPTED],
            "branching_profile": BRANCH_CFG_PATH.name,
        },
        "provenance": {
            "git_head": head.stdout.strip(),
            "git_dirty": bool(dirty.stdout.strip()),
            "observations_py_sha256": hashlib.sha256(obs_src).hexdigest(),
            "python": platform.python_version(),
            "numpy": np.__version__,
        },
        "golden_hashes": golden,
        "deterministic_across_runs": True,
        "runs_per_mode": args.runs,
        "timing_timer": _median_table(timing["timer"]),
        "timing_cprofile": _median_table(timing["cprofile"]),
        "payload_inventory": inventory,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
