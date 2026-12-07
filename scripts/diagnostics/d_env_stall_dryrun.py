"""D-ENV E6: count stall_onset anchors on natural MPPI runs of every catalog case.

One natural closed-loop run per case (ORCA, H2, steady, LiDAR/proprioception without depth,
seed from the case ID); anchors from ``action_branching_v3``. Writes a JSON summary.

    python scripts/diagnostics/d_env_stall_dryrun.py --catalog <catalog.json> --out <out.json>
"""

from __future__ import annotations

import argparse
import hashlib
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]


def _job(case: dict[str, Any]) -> dict[str, Any]:
    from omegaconf import OmegaConf

    from narrow_nav.dataset.action_branching import (
        detect_interaction_events,
        load_action_branching_config,
        run_natural_reference_episode,
    )
    from narrow_nav.dataset.mppi_screening import screening_sim_config
    from narrow_nav.navigation import load_mppi_baseline_config

    seed = int.from_bytes(hashlib.sha256(f"stall_dryrun|{case['case_id']}".encode()).digest()[:4], "big")
    try:
        sim, goal_tol = screening_sim_config(case, repo=ROOT, backend_id="orca", reaction_class="H2", episode_seed=seed)
        raw = OmegaConf.to_container(sim, resolve=True)
        raw["sensors"]["depth"] = None
        raw["simulation"]["observation_sensors"] = ["lidar", "imu", "wheel_encoder", "odometry"]
        ref = run_natural_reference_episode(
            OmegaConf.create(raw), episode_seed=seed, mppi_seed=100000 + seed % 100000,
            human_backend_id="orca",
            mppi_cfg=load_mppi_baseline_config(ROOT / "configs/navigation/mppi_baseline_v1.yaml"),
            include_depth=False,
        )
        cfg = load_action_branching_config(ROOT / "configs/dataset/action_branching_v3.yaml")
        det = detect_interaction_events(
            ref, cfg.anchor_policy, min_prefix_history_ns=cfg.min_prefix_history_ns,
            grid_dt_ns=cfg.dataset_grid_dt_ns, goal_xy=tuple(case["actors"]["robot"]["goal_world_m"]),
            goal_tolerance_m=goal_tol,
        )
    except Exception as exc:  # noqa: BLE001 - recorded
        return {"case_id": case["case_id"], "status": f"error: {type(exc).__name__}: {exc}"[:300]}
    stalls = det["stall_anchors"]
    return {
        "case_id": case["case_id"],
        "scenario_card_id": case["scenario_card_id"],
        "status": "ok",
        "end_reason": ref.end_reason,
        "stall_anchor_candidates": sum(s.get("status") in ("candidate", "event_member") for s in stalls),
        "stall_dropped": Counter(s.get("reason") for s in stalls if s.get("status") == "dropped"),
        "stall_only_events": sum(1 for e in det["events"] if not e.member_entity_ids),
        "stall_merged_into_approach": sum(
            1 for e in det["events"] if e.member_entity_ids and any(m["entity_id"] == "robot" for m in e.member_onsets)
        ),
        "approach_events": sum(1 for e in det["events"] if e.member_entity_ids),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--catalog", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=6)
    args = parser.parse_args(argv)
    cases = json.loads(args.catalog.read_text())["cases"]
    with ProcessPoolExecutor(
        max_workers=args.workers, mp_context=get_context("spawn"), max_tasks_per_child=1
    ) as pool:
        rows = list(pool.map(_job, cases))
    ok = [r for r in rows if r["status"] == "ok"]
    summary = {
        "runs": len(rows),
        "errors": [r for r in rows if r["status"] != "ok"],
        "stall_anchors": sum(r["stall_anchor_candidates"] for r in ok),
        "stall_only_events": sum(r["stall_only_events"] for r in ok),
        "stall_merged_into_approach": sum(r["stall_merged_into_approach"] for r in ok),
        "runs_with_stall_anchor": sum(1 for r in ok if r["stall_anchor_candidates"]),
        "by_card": {
            card: sum(r["stall_anchor_candidates"] for r in ok if r["scenario_card_id"] == card)
            for card in sorted({r["scenario_card_id"] for r in ok})
        },
        "rows": rows,
    }
    args.out.write_text(json.dumps(summary, indent=1, default=dict) + "\n")
    print(json.dumps({k: v for k, v in summary.items() if k != "rows"}, default=dict))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
