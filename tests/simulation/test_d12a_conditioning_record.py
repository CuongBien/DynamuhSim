"""D12a raw match errors (D12A-08) and primary-objective marking (D12A-09) on native branches.

Uses the 09.09 T03 corridor fixture, where the shield acts, plus a goal-reached fixture that
ends mid-horizon so post-terminal NaN handling is exercised. Evidence goes to
``runs/task_d12a_local/evidence/``.
"""

from __future__ import annotations

import json
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.dataset.action_branching import (
    BRANCHING_SCHEMA_VERSION,
    build_action_conditioned_label_record,
    execute_branch_family,
    load_action_branching_config,
    make_natural_closed_loop_spec,
    make_scripted_candidate_plan,
)
from narrow_nav.navigation import load_mppi_baseline_config
from tests.simulation.test_action_branching_09_09 import (
    BRANCH_CFG_PATH,
    MPPI_CFG_PATH,
    REPO_ROOT,
    _build_branch_sim_cfg,
    _get_case,
)

EVIDENCE_DIR = REPO_ROOT / "runs" / "task_d12a_local" / "evidence"
TOL = 0.05  # applied_match_tolerance_l2 in action_branching_v1.yaml (D12a, 2026-12-05)


def _write_evidence(name: str, payload: dict[str, Any]) -> None:
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    (EVIDENCE_DIR / f"{name}.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )


@pytest.fixture(scope="module")
def branches() -> Iterator[list[dict[str, Any]]]:
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi = load_mppi_baseline_config(MPPI_CFG_PATH)
    out: list[dict[str, Any]] = []
    fam = execute_branch_family(
        _build_branch_sim_cfg(
            _get_case("fa_head_on_w120"),
            backend_id="orca",
            episode_seed=90903,
            reaction_class="H2",
            variant="steady",
            include_depth=False,
        ),
        branch_family_id="fam_d12a_record_w120",
        split="train",
        episode_seed=90903,
        mppi_seed=190903,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi,
        branch_cfg=cfg,
        branch_specs=[
            make_scripted_candidate_plan("scripted_lateral_right", cfg),
            make_scripted_candidate_plan("scripted_advance", cfg),
            make_scripted_candidate_plan("scripted_turn_left", cfg),
            make_natural_closed_loop_spec(),
        ],
        include_depth=False,
    )
    out.extend(fam["branches"])
    fam_t = execute_branch_family(
        _build_branch_sim_cfg(
            _get_case("fa_head_on_w210"),
            backend_id="orca",
            episode_seed=90911,
            reaction_class="H1",
            variant="steady",
            include_depth=False,
            goal_override_xy=[-1.06, -0.36],
            human_start_override=[3.8, 0.6, -3.14159265],
        ),
        branch_family_id="fam_d12a_record_terminal",
        split="train",
        episode_seed=90911,
        mppi_seed=190911,
        anchor_time_ns=2_000_000_000,
        human_backend_id="orca",
        mppi_cfg=mppi,
        branch_cfg=cfg,
        branch_specs=[make_scripted_candidate_plan("scripted_advance", cfg)],
        include_depth=False,
    )
    out.extend(fam_t["branches"])
    yield out


def _scripted(branches: list[dict[str, Any]]) -> list[dict[str, Any]]:
    return [b for b in branches if b["future_10hz"]["proposed_candidate_10hz"] is not None]


def test_d12a_08_tc1_l2_equals_norm(branches: list[dict[str, Any]]) -> None:
    """TC1: stored L2 and |error| equal norm(applied_limited_10hz - proposed) per valid step."""
    summary: dict[str, dict[str, Any]] = {}
    for b in _scripted(branches):
        f10 = b["future_10hz"]
        # v3 (D12b-MIX) keeps every v2 field checked here.
        assert b["schema_version"] == BRANCHING_SCHEMA_VERSION == 3
        valid = f10["valid_horizon_mask"]
        diff = f10["applied_limited_10hz"] - f10["proposed_candidate_10hz"]
        l2 = f10["applied_vs_proposed_l2_10hz"]
        ae = f10["applied_vs_proposed_abs_err_10hz"]
        assert l2.shape == (30,) and ae.shape == (30, 3)
        expected = np.array([np.linalg.norm(d) for d in diff[valid]], dtype=np.float64)
        assert l2[valid].tobytes() == expected.tobytes()
        assert ae[valid].tobytes() == np.abs(diff[valid]).tobytes()
        summary[f"{b['branch_family_id']}/{b['branch_name']}"] = {
            "valid_steps": int(valid.sum()),
            "l2_max": float(np.max(l2[valid])),
        }
    _write_evidence("d12a_08_tc1_l2", {"status": "PASS", "branches": summary})


def test_d12a_08_tc2_nan_outside_valid(branches: list[dict[str, Any]]) -> None:
    """TC2: raw errors are NaN outside valid_horizon_mask (and everywhere without a proposal)."""
    summary: dict[str, dict[str, int]] = {}
    terminal_seen = False
    for b in branches:
        f10 = b["future_10hz"]
        valid = f10["valid_horizon_mask"]
        l2 = f10["applied_vs_proposed_l2_10hz"]
        ae = f10["applied_vs_proposed_abs_err_10hz"]
        assert np.isnan(l2[~valid]).all() and np.isnan(ae[~valid]).all()
        if f10["proposed_candidate_10hz"] is None:
            assert np.isnan(l2).all() and np.isnan(ae).all()
        else:
            assert np.isfinite(l2[valid]).all() and np.isfinite(ae[valid]).all()
        terminal_seen |= bool((~valid).any())
        summary[f"{b['branch_family_id']}/{b['branch_name']}"] = {
            "valid_steps": int(valid.sum()),
            "nan_steps": int(np.isnan(l2).sum()),
        }
    assert terminal_seen, "fixture must include a branch that ends mid-horizon"
    _write_evidence("d12a_08_tc2_nan", {"status": "PASS", "branches": summary})


def test_d12a_08_tc3_mask_recomputed_from_raw_fields(branches: list[dict[str, Any]]) -> None:
    """TC3: (no shield) & (L2 <= 0.05) rebuilt from the new field equals applied_matches_candidate_mask."""
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    assert cfg.applied_match_tolerance_l2 == TOL
    summary: dict[str, dict[str, int]] = {}
    for b in _scripted(branches):
        f10 = b["future_10hz"]
        l2 = f10["applied_vs_proposed_l2_10hz"]
        with np.errstate(invalid="ignore"):
            rebuilt = f10["valid_horizon_mask"] & ~f10["safety_intervened_10hz_mask"] & (l2 <= TOL)
        assert np.array_equal(rebuilt, f10["applied_matches_candidate_mask"])
        lbl = build_action_conditioned_label_record(b)
        with np.errstate(invalid="ignore"):
            rebuilt_lbl = (
                lbl["valid_horizon_mask"]
                & ~lbl["safety_intervened_10hz_mask"]
                & (
                    lbl["applied_vs_proposed_l2_10hz"]
                    <= lbl["conditioning_objectives"]["applied_sequence_conditioning"]["applied_match_tolerance_l2"]
                )
            )
        assert np.array_equal(
            rebuilt_lbl, lbl["conditioning_objectives"]["applied_sequence_conditioning"]["mask"]
        )
        summary[f"{b['branch_family_id']}/{b['branch_name']}"] = {
            "matched": int(f10["applied_matches_candidate_mask"].sum()),
            "shield": int(f10["safety_intervened_10hz_mask"].sum()),
        }
    _write_evidence("d12a_08_tc3_mask", {"status": "PASS", "tolerance_l2": TOL, "branches": summary})


def test_d12a_09_tc1_primary_objective_in_label(branches: list[dict[str, Any]]) -> None:
    """D12A-09 TC1: label records name the primary objective and the evaluation-only role."""
    for b in branches:
        lbl = build_action_conditioned_label_record(b)
        assert lbl["schema_version"] == BRANCHING_SCHEMA_VERSION == 3
        assert lbl["primary_objective"] == "requested_intervention_conditioning"
        app = lbl["conditioning_objectives"]["applied_sequence_conditioning"]
        assert app["role"] == "evaluation_only"
        assert app["applied_match_tolerance_l2"] == TOL
        assert lbl["applied_vs_proposed_l2_10hz"].shape == (30,)
        assert lbl["applied_vs_proposed_abs_err_10hz"].shape == (30, 3)
    _write_evidence(
        "d12a_09_tc1_primary_objective",
        {
            "status": "PASS",
            "label_records_checked": len(branches),
            "primary_objective": "requested_intervention_conditioning",
            "applied_sequence_conditioning_role": "evaluation_only",
        },
    )


def test_d12a_label_rejects_v1_branch_record(branches: list[dict[str, Any]]) -> None:
    """A branch record without the v2 fields, or with finite errors after terminal, is rejected."""
    b = dict(branches[0])
    b["future_10hz"] = {
        k: v for k, v in branches[0]["future_10hz"].items() if k != "applied_vs_proposed_l2_10hz"
    }
    with pytest.raises(ContractError, match="schema v2"):
        build_action_conditioned_label_record(b)
    term = next(x for x in branches if not x["future_10hz"]["valid_horizon_mask"].all())
    forged = dict(term)
    forged["future_10hz"] = dict(term["future_10hz"])
    l2 = term["future_10hz"]["applied_vs_proposed_l2_10hz"].copy()
    l2[-1] = 0.0
    forged["future_10hz"]["applied_vs_proposed_l2_10hz"] = l2
    with pytest.raises(ContractError, match="NaN outside the valid horizon"):
        build_action_conditioned_label_record(forged)


def test_d12a_config_conditioning_block(tmp_path: Path) -> None:
    """Loader exposes the D12a decision and rejects an unknown primary objective."""
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    assert cfg.conditioning_provisional_pending_researcher_approval is False
    assert cfg.primary_objective == "requested_intervention_conditioning"
    assert cfg.applied_sequence_role == "evaluation_only"
    text = BRANCH_CFG_PATH.read_text(encoding="utf-8")
    bad = tmp_path / "bad.yaml"
    bad.write_text(
        text.replace(
            "primary_objective: requested_intervention_conditioning",
            "primary_objective: something_else",
        ),
        encoding="utf-8",
    )
    with pytest.raises(ConfigurationError, match="primary_objective"):
        load_action_branching_config(bad)
