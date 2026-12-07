"""D-ENV E6 native gate: a real MPPI stall anchor, its K = 4 branch family, bit-exact replay.

``in_crossing_w120`` (ORCA, H3, seed 90903): the natural MPPI run waits for the crossing human;
profile ``action_branching_v3`` finds a ``stall_onset`` anchor (4.2 s, apart from the
approach anchor at 2.0 s). The family at that anchor has the K = 4 branch set, and replaying
the reference, the detection and every branch gives the same bits.
"""

from __future__ import annotations

from typing import Any

import numpy as np
import pytest

from narrow_nav.dataset.action_branching import (
    build_branch_set_specs,
    detect_interaction_events,
    execute_branch_family,
    load_action_branching_config,
    run_natural_reference_episode,
)
from narrow_nav.navigation import load_mppi_baseline_config
from tests.simulation.test_action_branching_09_09 import (
    MPPI_CFG_PATH,
    REPO_ROOT,
    _build_branch_sim_cfg,
    _get_case,
)

V3_PATH = REPO_ROOT / "configs" / "dataset" / "action_branching_v3.yaml"
CASE_ID = "in_crossing_w120"
LOGICAL_ID = "in_crossing_w120_orca_h3_s90903"
SEED = 90903
MPPI_SEED = 190903
GOAL_TOLERANCE_M = 0.33154018


def _sim_cfg() -> Any:
    case = _get_case(CASE_ID)
    return _build_branch_sim_cfg(
        case, backend_id="orca", episode_seed=SEED, reaction_class="H3", variant="steady",
        include_depth=False, duration_ns=round(case["timeout_s"] * 20) * 50_000_000,
    )


def _reference() -> Any:
    return run_natural_reference_episode(
        _sim_cfg(), episode_seed=SEED, mppi_seed=MPPI_SEED, human_backend_id="orca",
        mppi_cfg=load_mppi_baseline_config(MPPI_CFG_PATH), include_depth=False,
    )


def _detect(cfg: Any, ref: Any) -> dict[str, Any]:
    goal = tuple(_get_case(CASE_ID)["actors"]["robot"]["goal_world_m"])
    return detect_interaction_events(
        ref, cfg.anchor_policy, min_prefix_history_ns=cfg.min_prefix_history_ns,
        grid_dt_ns=cfg.dataset_grid_dt_ns, goal_xy=goal, goal_tolerance_m=GOAL_TOLERANCE_M,
    )


def _family(cfg: Any, anchor: Any) -> dict[str, Any]:
    specs, _ = build_branch_set_specs(
        cfg, logical_episode_id=LOGICAL_ID, interaction_event_id=anchor.interaction_event_id,
        anchor_role=anchor.anchor_role,
    )
    return execute_branch_family(
        _sim_cfg(), branch_family_id=f"{LOGICAL_ID}_{anchor.interaction_event_id}", split="train",
        episode_seed=SEED, mppi_seed=MPPI_SEED, anchor_time_ns=anchor.anchor_time_ns,
        human_backend_id="orca", mppi_cfg=load_mppi_baseline_config(MPPI_CFG_PATH),
        branch_cfg=cfg, branch_specs=specs, include_depth=False, anchor_context=anchor,
    )


@pytest.fixture(scope="module")
def run() -> dict[str, Any]:
    cfg = load_action_branching_config(V3_PATH)
    ref = _reference()
    det = _detect(cfg, ref)
    stall = next(e for e in det["events"] if any(m["entity_id"] == "robot" for m in e.member_onsets))
    (anchor,) = stall.anchor_contexts(LOGICAL_ID, cfg.anchor_policy)
    return {"cfg": cfg, "ref": ref, "det": det, "event": stall, "anchor": anchor, "family": _family(cfg, anchor)}


def test_real_stall_anchor_has_the_k4_branch_set(run: dict[str, Any]) -> None:
    event, family = run["event"], run["family"]
    assert event.member_onsets[0]["trigger_rule"] in ("stall_onset", "stall_onset_at_min_history")
    assert event.early_anchor_time_ns % 100_000_000 == 0
    assert event.early_anchor_time_ns >= 2_000_000_000
    assert event.late_anchor_time_ns is None
    names = [b["branch_name"] for b in family["branches"]]
    assert len(names) == 4 and names[:3] == ["natural_closed_loop_mppi", "scripted_advance", "scripted_stop"]


def test_stall_family_replays_bit_exact(run: dict[str, Any]) -> None:
    cfg, ref = run["cfg"], run["ref"]
    ref2 = _reference()
    for field in ("time_ns", "robot_xy", "human_xy"):
        assert getattr(ref, field).tobytes() == getattr(ref2, field).tobytes(), field
    det2 = _detect(cfg, ref2)
    assert [e.to_dict() for e in det2["events"]] == [e.to_dict() for e in run["det"]["events"]]
    again = _family(cfg, run["anchor"])
    for first, second in zip(run["family"]["branches"], again["branches"], strict=True):
        assert first["prefix_fingerprint"] == second["prefix_fingerprint"]
        for group in ("future_10hz", "post_native_50ms"):
            for key, val in first[group].items():
                if isinstance(val, np.ndarray):
                    assert val.tobytes() == np.asarray(second[group][key]).tobytes(), f"{group}.{key}"
                elif key != "m1_human_trajectory_target":
                    assert val == second[group][key], f"{group}.{key}"
