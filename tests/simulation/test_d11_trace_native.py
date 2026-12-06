"""D11-STORAGE native gate: a compact training trace still lets the 4a draw be rechecked.

``fa_head_on_w120`` (ORCA, H2, seed 90903), profile ``action_branching_v2``: the late anchor
resolves to 4a (see ``test_d12b_branch_set``). The natural branch and the 4a branch run with
trace recording on a ``top_k_by_cost_plus_random`` profile. The K and M used here are test
values only; the production K is measured at the pilot.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from narrow_nav.dataset.action_branching import (
    MPPISampledCandidateRequest,
    build_branch_set_specs,
    detect_interaction_events,
    execute_branch_family,
    load_action_branching_config,
)
from narrow_nav.dataset.trace_storage_policy import verify_mppi_sampled_provenance
from narrow_nav.navigation import (
    MPPITraceReader,
    load_mppi_baseline_config,
    load_mppi_trace_profile,
)
from tests.simulation.test_action_branching_09_09 import MPPI_CFG_PATH, REPO_ROOT
from tests.simulation.test_d12b_branch_set import (
    DT_NS,
    LOGICAL_ID,
    MPPI_SEED,
    SEED,
    V2_PATH,
    _reference,
    _sim_cfg,
)

TRACE_CFG = REPO_ROOT / "configs" / "navigation" / "mppi_trace_v1.yaml"
TEST_K, TEST_M = 8, 8


@pytest.fixture(scope="module")
def family(tmp_path_factory: pytest.TempPathFactory) -> dict[str, Any]:
    cfg = load_action_branching_config(V2_PATH)
    det = detect_interaction_events(
        _reference(),
        cfg.anchor_policy,
        min_prefix_history_ns=cfg.min_prefix_history_ns,
        grid_dt_ns=cfg.dataset_grid_dt_ns,
    )
    for event in det["events"]:
        for anchor in event.anchor_contexts(LOGICAL_ID, cfg.anchor_policy):
            specs, selection = build_branch_set_specs(
                cfg,
                logical_episode_id=LOGICAL_ID,
                interaction_event_id=anchor.interaction_event_id,
                anchor_role=anchor.anchor_role,
            )
            if selection.alternative_kind == "4a":
                break
        else:
            continue
        break
    else:
        pytest.fail("no 4a anchor in the fixture episode")
    natural = next(s for s in specs if s.branch_name == "natural_closed_loop_mppi")
    sampled = next(s for s in specs if isinstance(s, MPPISampledCandidateRequest))
    base, _ = load_mppi_trace_profile(TRACE_CFG, "pilot_full_p23")
    compact = replace(
        base,
        profile_name="compact_train_topk_random",
        retain_sampled_trajectories=False,
        retain_iteration_traces=False,
        candidate_retention_mode="top_k_by_cost_plus_random",
        candidate_retention_k=TEST_K,
        candidate_retention_random_m=TEST_M,
        sampling_policy_version="top_k_lowest_cost_plus_uniform_random_v1",
    )
    root = tmp_path_factory.mktemp("d11_traces")
    fam = execute_branch_family(
        _sim_cfg(),
        branch_family_id=f"{LOGICAL_ID}_{anchor.interaction_event_id}",
        split="train",
        episode_seed=SEED,
        mppi_seed=MPPI_SEED,
        anchor_time_ns=anchor.anchor_time_ns,
        human_backend_id="orca",
        mppi_cfg=load_mppi_baseline_config(MPPI_CFG_PATH),
        branch_cfg=cfg,
        branch_specs=[natural, sampled],
        include_depth=False,
        trace_root_dir=root,
        trace_profile=compact,
        anchor_context=anchor,
    )
    return {"anchor": anchor, "family": fam, "mppi_cfg": load_mppi_baseline_config(MPPI_CFG_PATH)}


def _trace(branch: dict[str, Any]) -> MPPITraceReader:
    return MPPITraceReader(Path(branch["published_mppi_trace_dir"]))


def test_d11_n1_natural_compact_trace_keeps_anchor_in_full(family: dict[str, Any]) -> None:
    natural = family["family"]["branches"][0]
    reader = _trace(natural)
    assert reader.verify_integrity()["verified"] is True
    anchor_tick = family["anchor"].anchor_time_ns // DT_NS
    flagged = [r["tick"] for r in reader.plans if r["full_retention_anchor"]]
    assert flagged == [anchor_tick]
    anchor = reader.anchor_plan(anchor_tick)
    b = int(anchor["plan_record"]["num_samples_total"])
    assert anchor["sampled_controls"].shape == (b, 30, 3)
    assert anchor["sampled_controls"].dtype == np.float64
    # Ordinary ticks keep only K + M candidates.
    assert reader.tensors["candidate_indices"].shape[1] == TEST_K + TEST_M


def test_d11_n2_4a_provenance_rechecked_from_natural_trace(family: dict[str, Any]) -> None:
    natural, sampled = family["family"]["branches"]
    assert sampled["candidate_source_kind"] == "mppi_sampled"
    reader = _trace(natural)
    out = verify_mppi_sampled_provenance(
        sampled,
        reader,
        control_dt_ns=DT_NS,
        include_structured_candidates=family["mppi_cfg"].include_structured_candidates,
    )
    assert out["verified"] is True
    assert out["candidate_index"] == sampled["alternative_selection"]["candidate_index"]


def test_d11_n3_intervention_trace_has_no_anchor_plan(family: dict[str, Any]) -> None:
    sampled = family["family"]["branches"][1]
    reader = _trace(sampled)
    assert reader.verify_integrity()["verified"] is True
    anchor_tick = family["anchor"].anchor_time_ns // DT_NS
    assert max(r["tick"] for r in reader.plans) == anchor_tick - 1
    assert not any(r["full_retention_anchor"] for r in reader.plans)
