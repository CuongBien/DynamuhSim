"""D11-STORAGE: measure K with the top-K weight-mass rule on full MPPI traces.

Rule (``narrow_nav.navigation.trace.topk_weight_mass_rule``): K is the smallest count whose
top-K candidates keep ``>= 99 %`` of the total MPPI weight on ``>= 95 %`` of the ticks.

Three modes:

* ``--freeze-k --trace-index INDEX.jsonl``: the post-pilot step (D11-STORAGE addendum
  2026-12-06). INDEX lists one pilot trace per line (``{"trace_dir", "split", "backend",
  "scenario_card_id"}``); only split ``train`` is measured (K applies to train shards only).
  ``K = min(ceil_to_multiple_of_8(K_rule), B - M)`` with B = ``num_samples`` of the MPPI config
  and M from the profile. Writes the evidence JSON, then K, the evidence path and a bumped
  ``sampling_policy_version`` into ``mppi_trace_v1.yaml``. Refuses when K is already set
  (K is frozen for the whole production). K per backend/card is reported only.

* ``--traces DIR [DIR ...]``: read published ``pilot_full_p23`` traces (the pilot input);
* ``--simulate``: a PRELIMINARY run before the pilot exists. It records natural closed-loop
  MPPI episodes with ``pilot_full_p23`` (in-distribution backends ORCA/AVM/CSM, H1-H3 in
  turn, every scenario card, widths 0.9/1.5/2.1 m), publishes each trace under
  ``--trace-root``, measures it through ``MPPITraceReader`` and deletes it.

Besides K it reports, per tick, how alike the top-K candidates are (RMS distance between
control sequences, against the same measure over the whole batch).

Usage (native)::

    env -u PYTHONPATH -u DISPLAY -u WAYLAND_DISPLAY MUJOCO_GL=egl \
        runs/native_runtime/venv/bin/python -B scripts/diagnostics/d11_topk_weight_mass.py \
        --simulate --trace-root <scratch> --out runs/d11_topk_weight_mass/preliminary.json
"""

from __future__ import annotations

import argparse
import json
import platform
import shutil
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path
from time import perf_counter
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT)]

MASS_MIN = 0.99
TICK_FRACTION_MIN = 0.95
BACKENDS = ("orca", "avm_jupedsim", "csm_jupedsim")
CLASSES = ("H1", "H2", "H3")
WIDTHS = (0.9, 1.5, 2.1)
TRACE_CFG = ROOT / "configs/navigation/mppi_trace_v1.yaml"
MPPI_CFG = ROOT / "configs/navigation/mppi_baseline_v1.yaml"
COMPACT = "compact_train_topk_random"


def _rms_spread(controls: np.ndarray, pairs: int = 256, seed: int = 0) -> float:
    """Mean RMS distance between random pairs of control sequences (shape (n, H, 3))."""
    n = controls.shape[0]
    if n < 2:
        return 0.0
    rng = np.random.default_rng(seed)
    a = rng.integers(0, n, pairs)
    b = rng.integers(0, n, pairs)
    keep = a != b
    diff = controls[a[keep]] - controls[b[keep]]
    return float(np.mean(np.sqrt(np.mean(diff**2, axis=(1, 2)))))


def _trace_stats(trace_dir: Path, k_probe: int) -> dict[str, Any]:
    from narrow_nav.core.errors import ContractError
    from narrow_nav.navigation import MPPITraceReader
    from narrow_nav.navigation.trace import trace_weight_rows

    reader = MPPITraceReader(trace_dir)
    verify_warnings: list[str] = []
    try:
        verify_warnings = list(reader.verify_integrity()["warnings"])
        verify_error = None
    except ContractError as exc:
        # Known 09.08 verifier limit: it recomputes the softmax from float32 costs. Any other
        # integrity failure stops the measurement.
        if not str(exc).startswith("softmax weight mismatch"):
            raise
        verify_error = str(exc)
    rows = trace_weight_rows(reader)
    k_t: list[int] = []
    spread_top: list[float] = []
    spread_all: list[float] = []
    executed = [i for i, rec in enumerate(reader.plans) if rec["optimizer_executed"]]
    for row, i in zip(rows, executed, strict=True):
        w = np.asarray(row, dtype=np.float64)
        cum = np.cumsum(np.sort(w)[::-1]) / float(np.sum(w))
        k_t.append(int(np.searchsorted(cum, MASS_MIN - 1e-12)) + 1)
        controls = reader.tensors["sampled_controls"][i].astype(np.float64)
        costs = reader.tensors["candidate_costs"][i]
        top = np.argsort(costs, kind="stable")[:k_probe]
        spread_top.append(_rms_spread(controls[top], seed=i))
        spread_all.append(_rms_spread(controls, seed=i))
    return {
        "weight_rows": [np.asarray(r, dtype=np.float64) for r in rows],
        "k_per_tick": k_t,
        "spread_top": spread_top,
        "spread_all": spread_all,
        "batch_size": int(reader.plans[0]["num_samples_total"]),
        "trace_bytes": int(reader.manifest["total_disk_bytes"]),
        "verify_error": verify_error,
        "verify_warnings": verify_warnings,
        "num_plans": len(reader.plans),
    }


def _simulate_one(job: tuple[int, str, str, str, str, int]) -> dict[str, Any]:
    index, case_id, backend, h_class, trace_root, k_probe = job
    import narrow_nav.dataset.action_branching as ab
    from narrow_nav.core.actions import RobotAction
    from narrow_nav.navigation import (
        MPPITraceRecorder,
        load_mppi_baseline_config,
        load_mppi_trace_profile,
    )
    from tests.simulation.test_action_branching_09_09 import (
        MPPI_CFG_PATH,
        _build_branch_sim_cfg,
        _get_case,
    )

    case = _get_case(case_id)
    seed, mppi_seed = 911_000 + index, 1_911_000 + index
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    profile, trace_sha = load_mppi_trace_profile(TRACE_CFG, "pilot_full_p23")
    sim_cfg = _build_branch_sim_cfg(
        case,
        backend_id=backend,
        episode_seed=seed,
        reaction_class=h_class,
        include_depth=False,
        duration_ns=round(case["timeout_s"] * 1e9),
    )
    ep_id = f"d11_k_{index}"
    rt = ab._build_closed_loop_runtime(
        sim_cfg,
        ep_id=ep_id,
        mppi_cfg=mppi_cfg,
        mppi_seed=mppi_seed,
        human_backend_id=backend,
        include_depth=False,
    )
    recorder = MPPITraceRecorder(
        episode_id=ep_id,
        mppi_config=mppi_cfg,
        storage_profile=profile,
        trace_config_sha256=trace_sha,
        mppi_seed=mppi_seed,
    )
    trace_dir = Path(trace_root) / ep_id
    try:
        rt.engine.load(sim_cfg)
        obs = rt.engine.reset(seed=seed)
        rt.sync.ingest_observation(obs)
        truth = rt.engine.get_ground_truth()
        past: list[Any] = []
        for tick in range(2 + round(case["timeout_s"] / mppi_cfg.control_dt_s)):
            t_ns = obs.stamp.timestamp.time_ns
            view = rt.reader.build_view(t_ns, tick=tick, past_actions=past)
            plan = rt.controller.plan(view)
            recorder.record_plan(plan, tick=tick)
            res = rt.engine.step(
                RobotAction(
                    entity_id=truth.robot.entity_id,
                    velocity=plan.cmd_filtered,
                    timestamp=truth.stamp.timestamp,
                )
            )
            recorder.record_execution(plan_id=plan.plan_id, step_result=res)
            lim = res.limited.robot.velocity
            past.append(
                ab.ActionSubtick(
                    t_ns, res.observation.stamp.timestamp.time_ns,
                    lim.linear_x, lim.linear_y, lim.angular_z,
                )
            )
            rt.sync.ingest_samples(res.sensor_samples)
            obs, truth = res.observation, res.ground_truth
            if res.terminated or res.truncated:
                break
        end_reason = str(rt.engine.get_metadata().end_reason)
    finally:
        rt.engine.close()
    recorder.publish(trace_dir)
    try:
        stats = _trace_stats(trace_dir, k_probe)
    finally:
        shutil.rmtree(trace_dir, ignore_errors=True)
    stats.update(
        {
            "case_id": case_id,
            "scenario_card_id": case["scenario_card_id"],
            "width_m": case["corridor_geometry"]["corridor_width_m"],
            "backend": backend,
            "reaction_class": h_class,
            "end_reason": end_reason,
        }
    )
    return stats


def main(argv: list[str] | None = None) -> int:
    from narrow_nav.navigation.trace import topk_weight_mass_rule

    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--traces", nargs="*", type=Path, default=[])
    parser.add_argument("--simulate", action="store_true")
    parser.add_argument("--trace-root", type=Path)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--k-probe", type=int, default=16, help="top-K size for the spread statistic")
    parser.add_argument("--freeze-k", action="store_true")
    parser.add_argument("--trace-index", type=Path)
    parser.add_argument("--trace-config", type=Path, default=TRACE_CFG)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit(f"{args.out} exists; refusing to overwrite")
    if args.freeze_k:
        return freeze_k(args)
    if args.simulate == bool(args.traces):  # --freeze-k returned above
        raise SystemExit("give exactly one of --simulate or --traces")
    started = perf_counter()
    if args.simulate:
        if args.trace_root is None:
            raise SystemExit("--simulate needs --trace-root (scratch space for full traces)")
        args.trace_root.mkdir(parents=True, exist_ok=True)
        catalog = json.loads((ROOT / "runs/task_09_01_local/catalog.json").read_text(encoding="utf-8"))
        cases = [
            c["case_id"]
            for c in catalog["cases"]
            if c["corridor_geometry"]["corridor_width_m"] in WIDTHS
            and "counterexample" not in c["case_id"]
            and c["interaction"] != "following"
            and c["interaction"] != "pedestrian_overtaking"
        ]
        jobs = []
        for i, (case_id, backend) in enumerate((c, b) for c in cases for b in BACKENDS):
            jobs.append((i, case_id, backend, CLASSES[i % 3], str(args.trace_root), args.k_probe))
        with ProcessPoolExecutor(max_workers=args.workers, mp_context=get_context("spawn")) as pool:
            episodes = list(pool.map(_simulate_one, jobs))
        source = "PRELIMINARY_SIMULATION_NOT_PILOT"
    else:
        episodes = [{"trace": str(d), **_trace_stats(d, args.k_probe)} for d in args.traces]
        source = "PUBLISHED_TRACES"

    all_rows = [r for e in episodes for r in e["weight_rows"]]
    overall = topk_weight_mass_rule(all_rows, mass_min=MASS_MIN, tick_fraction_min=TICK_FRACTION_MIN)
    groups: dict[str, dict[str, Any]] = {}
    for key in ("backend", "scenario_card_id", "reaction_class"):
        values = sorted({e.get(key) for e in episodes if e.get(key) is not None})
        groups[key] = {
            v: topk_weight_mass_rule(
                [r for e in episodes if e.get(key) == v for r in e["weight_rows"]],
                mass_min=MASS_MIN,
                tick_fraction_min=TICK_FRACTION_MIN,
            )["k"]
            for v in values
        }
    spread_top = np.asarray([s for e in episodes for s in e["spread_top"]])
    spread_all = np.asarray([s for e in episodes for s in e["spread_all"]])
    head = subprocess.run(["git", "rev-parse", "HEAD"], check=False, cwd=ROOT, capture_output=True, text=True).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain"], check=False, cwd=ROOT, capture_output=True, text=True).stdout.strip())
    payload = {
        "diagnostic": "d11_topk_weight_mass",
        "source": source,
        "provenance": {
            "git_head": head,
            "git_dirty": dirty,
            "python": platform.python_version(),
            "numpy": np.__version__,
            "wall_s": round(perf_counter() - started, 1),
        },
        "rule": overall,
        "k_by_group": groups,
        "top_k_probe": args.k_probe,
        "rms_spread_top_k_median": float(np.median(spread_top)) if spread_top.size else None,
        "rms_spread_batch_median": float(np.median(spread_all)) if spread_all.size else None,
        "verify_softmax_mismatch_episodes": sum(e["verify_error"] is not None for e in episodes),
        "episodes": [
            {k: v for k, v in e.items() if k not in ("weight_rows", "spread_top", "spread_all", "k_per_tick")}
            | {"ticks": len(e["k_per_tick"]), "k_per_tick_p95": int(np.percentile(e["k_per_tick"], 95, method="higher"))}
            for e in episodes
        ],
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=1, sort_keys=True), encoding="utf-8")
    print(json.dumps({k: payload[k] for k in ("source", "rule", "k_by_group", "rms_spread_top_k_median", "rms_spread_batch_median")}, indent=1))
    return 0


def _compact_block(text: str) -> tuple[int, int]:
    start = text.index(f"  {COMPACT}:\n")
    end = text.find("\n\n", start)
    return start, len(text) if end < 0 else end


def freeze_k(args: argparse.Namespace) -> int:
    """Post-pilot K: measure on train pilot traces, write evidence, then freeze K in the YAML."""
    import re

    from omegaconf import OmegaConf

    from narrow_nav.navigation import load_mppi_baseline_config
    from narrow_nav.navigation.trace import freeze_compact_k, topk_weight_mass_rule

    if args.trace_index is None:
        raise SystemExit("--freeze-k needs --trace-index")
    profile = OmegaConf.to_container(OmegaConf.load(args.trace_config), resolve=True)["profiles"][COMPACT]
    if profile["candidate_retention_k"] is not None:
        raise SystemExit(f"K is frozen at {profile['candidate_retention_k']}; refusing to change it")
    rule_cfg = profile["candidate_retention_k_rule"]
    random_m = int(profile["candidate_retention_random_m"])
    batch = int(load_mppi_baseline_config(MPPI_CFG).num_samples)
    entries = [
        json.loads(line)
        for line in args.trace_index.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    train = [e for e in entries if e["split"] == "train"]
    if not train:
        raise SystemExit("no train trace in the index")
    episodes = []
    for entry in train:
        stats = _trace_stats(Path(entry["trace_dir"]), args.k_probe)
        if stats["verify_error"] is not None:
            # A trace that does not verify is an invariant breach: stop, never measure on it.
            raise SystemExit(f"{entry['trace_dir']}: {stats['verify_error']}")
        if stats["batch_size"] != batch:
            raise SystemExit(f"{entry['trace_dir']}: batch {stats['batch_size']} != B {batch}")
        episodes.append({**entry, **stats})
    rows = [r for e in episodes for r in e["weight_rows"]]
    rule = topk_weight_mass_rule(
        rows,
        mass_min=float(rule_cfg["top_k_weight_mass_min"]),
        tick_fraction_min=float(rule_cfg["tick_fraction_min"]),
    )
    k = freeze_compact_k(
        rule["k"],
        batch_size=batch,
        random_m=random_m,
        multiple=int(rule_cfg["round_up_to_multiple_of"]),
    )
    by_group = {
        key: {
            value: topk_weight_mass_rule(
                [r for e in episodes if e.get(key) == value for r in e["weight_rows"]],
                mass_min=float(rule_cfg["top_k_weight_mass_min"]),
                tick_fraction_min=float(rule_cfg["tick_fraction_min"]),
            )["k"]
            for value in sorted({e.get(key) for e in episodes if e.get(key) is not None})
        }
        for key in ("backend", "scenario_card_id")
    }
    old_version = profile["sampling_policy_version"]
    match = re.fullmatch(r"(.*_v)(\d+)", old_version)
    if match is None:
        raise SystemExit(f"cannot bump sampling_policy_version {old_version!r}")
    new_version = f"{match.group(1)}{int(match.group(2)) + 1}"
    payload = {
        "diagnostic": "d11_freeze_k",
        "source": "PILOT_TRAIN_TRACES",
        "trace_index": str(args.trace_index),
        "train_traces": len(train),
        "excluded_non_train_traces": len(entries) - len(train),
        "rule": rule,
        "batch_size_B": batch,
        "random_M": random_m,
        "formula": "K = min(ceil_to_multiple_of_8(K_rule), B - M)",
        "k_frozen": k,
        "k_by_group_report_only": by_group,
        "sampling_policy_version": {"from": old_version, "to": new_version},
        "verify_warnings": sorted({w for e in episodes for w in e.get("verify_warnings", ())}),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=1, sort_keys=True), encoding="utf-8")
    text = args.trace_config.read_text(encoding="utf-8")
    start, end = _compact_block(text)
    block = text[start:end]
    evidence = args.out.resolve()
    try:
        evidence = evidence.relative_to(ROOT)
    except ValueError:
        pass
    replaced = (
        block.replace("    candidate_retention_k: null\n", f"    candidate_retention_k: {k}\n", 1)
        .replace(
            "    candidate_retention_k_evidence: null\n",
            f"    candidate_retention_k_evidence: {evidence.as_posix()}\n",
            1,
        )
        .replace(
            f"    sampling_policy_version: {old_version}",
            f"    sampling_policy_version: {new_version}",
            1,
        )
    )
    if replaced.count(f"candidate_retention_k: {k}\n") != 1 or new_version not in replaced:
        raise SystemExit("could not update the compact profile block")
    args.trace_config.write_text(text[:start] + replaced + text[end:], encoding="utf-8")
    print(json.dumps({k_: payload[k_] for k_ in ("rule", "k_frozen", "sampling_policy_version")}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
