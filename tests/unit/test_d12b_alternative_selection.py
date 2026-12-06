"""D12b-MIX part 2 (P3): deterministic choice of the 4th (alternative) branch.

Covers the parts of the branch set that do not depend on the still-open anchor definition
(D12B_ANCHORS_REPORT) or on the still-open 4a exclusion rule (D12B_BRANCH_SET_REPORT).
"""

from __future__ import annotations

import math
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.dataset.action_branching import (
    ALTERNATIVE_SELECTION_VERSION,
    BranchCandidatePlan,
    MPPISampledCandidateRequest,
    load_action_branching_config,
    make_alternative_branch_plan,
    make_scripted_candidate_plan,
    select_alternative_branch,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
BRANCH_CFG_PATH = REPO_ROOT / "configs" / "dataset" / "action_branching_v1.yaml"
# Pool decided on 2026-12-05 (RESEARCHER_DECISION_REGISTER.md, D12b-MIX). Order fixes the
# hash-to-profile mapping; it moves into action_branching_v2.yaml once P2 is unblocked.
POOL = ("scripted_slow", "scripted_lateral_left", "scripted_lateral_right", "scripted_turn_left")
N_KEYS = 4000
SIGMAS = 4.0


def _keys(n: int) -> list[tuple[str, str, str]]:
    return [
        (f"ep_{i // 4:05d}", f"event_{(i // 2) % 2:03d}", "early" if i % 2 == 0 else "late")
        for i in range(n)
    ]


def test_selection_is_deterministic_and_pinned() -> None:
    a = select_alternative_branch("ep_00001", "event_000", "early", scripted_pool=POOL)
    b = select_alternative_branch("ep_00001", "event_000", "early", scripted_pool=POOL)
    assert a == b
    assert a.selection_version == ALTERNATIVE_SELECTION_VERSION
    # Golden value: any change to the hash material or mapping must bump the version.
    fixture = select_alternative_branch(
        "fixture_fa_head_on_w120_s90903", "fixture_event_002", "early", scripted_pool=POOL
    )
    assert fixture.alternative_kind == "4b"
    assert fixture.scripted_profile == "scripted_lateral_left"
    assert fixture.candidate_sampling_seed is None
    assert len(fixture.selection_hash_sha256) == 64


def test_selection_depends_on_every_key_field() -> None:
    base = select_alternative_branch("ep_00001", "event_000", "early", scripted_pool=POOL)
    others = [
        select_alternative_branch("ep_00002", "event_000", "early", scripted_pool=POOL),
        select_alternative_branch("ep_00001", "event_001", "early", scripted_pool=POOL),
        select_alternative_branch("ep_00001", "event_000", "late", scripted_pool=POOL),
    ]
    assert len({base.selection_hash_sha256, *(o.selection_hash_sha256 for o in others)}) == 4


def test_4a_4b_split_is_balanced_over_4000_keys() -> None:
    sel = [select_alternative_branch(*k, scripted_pool=POOL) for k in _keys(N_KEYS)]
    counts = Counter(s.alternative_kind for s in sel)
    assert set(counts) == {"4a", "4b"}
    half_sd = math.sqrt(N_KEYS * 0.25)
    assert abs(counts["4a"] - N_KEYS / 2) <= SIGMAS * half_sd, counts


def test_4b_profiles_are_uniform_over_pool() -> None:
    sel = [select_alternative_branch(*k, scripted_pool=POOL) for k in _keys(N_KEYS)]
    picks = Counter(s.scripted_profile for s in sel if s.alternative_kind == "4b")
    n = sum(picks.values())
    assert set(picks) == set(POOL)
    sd = math.sqrt(n * 0.25 * 0.75)
    for name in POOL:
        assert abs(picks[name] - n / 4) <= SIGMAS * sd, picks


def test_kind_specific_fields() -> None:
    sel = [select_alternative_branch(*k, scripted_pool=POOL) for k in _keys(400)]
    seeds = []
    for s in sel:
        if s.alternative_kind == "4a":
            assert s.scripted_profile is None
            assert isinstance(s.candidate_sampling_seed, int)
            assert 0 <= s.candidate_sampling_seed < 2**64
            seeds.append(s.candidate_sampling_seed)
        else:
            assert s.candidate_sampling_seed is None
            assert s.scripted_profile in POOL
    assert len(set(seeds)) == len(seeds)


def test_4b_plan_is_scripted_and_known_before_anchor() -> None:
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    sel = next(
        s
        for s in (select_alternative_branch(*k, scripted_pool=POOL) for k in _keys(40))
        if s.alternative_kind == "4b"
    )
    plan = make_alternative_branch_plan(sel, cfg)
    assert isinstance(plan, BranchCandidatePlan)
    ref = make_scripted_candidate_plan(sel.scripted_profile, cfg)
    assert plan.known_before_anchor is True
    assert plan.branch_name == sel.scripted_profile
    assert plan.candidate_source_kind == "scripted"
    assert plan.data_regime == "interventional_counterfactual"
    assert plan.safety_shield_active is True
    assert plan.stress_test_safety_disabled is False
    assert plan.proposed_10hz_controls is not None
    assert plan.proposed_10hz_controls.shape == (30, 3)
    np.testing.assert_array_equal(plan.proposed_10hz_controls, ref.proposed_10hz_controls)
    assert plan.candidate_id == ref.candidate_id
    meta = plan.alternative_selection
    assert meta is not None
    assert meta["alternative_kind"] == "4b"
    assert meta["selection_hash_sha256"] == sel.selection_hash_sha256
    assert meta["scripted_profile"] == sel.scripted_profile


def test_4a_plan_is_deferred_to_the_anchor() -> None:
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    sel = next(
        s
        for s in (select_alternative_branch(*k, scripted_pool=POOL) for k in _keys(40))
        if s.alternative_kind == "4a"
    )
    req = make_alternative_branch_plan(sel, cfg)
    assert isinstance(req, MPPISampledCandidateRequest)
    assert req.branch_name == "mppi_sampled_candidate"
    assert req.selection == sel


@pytest.mark.parametrize(
    ("args", "pool", "error"),
    [
        (("ep_00001", "event_000", "middle"), POOL, ContractError),
        (("Ep-1", "event_000", "early"), POOL, ContractError),
        (("ep_00001", "", "early"), POOL, ContractError),
        (("ep_00001", "event_000", "early"), (), ConfigurationError),
        (("ep_00001", "event_000", "early"), ("scripted_slow", "scripted_slow"), ConfigurationError),
    ],
)
def test_invalid_inputs_are_rejected(
    args: tuple[str, str, str], pool: tuple[str, ...], error: type[Exception]
) -> None:
    with pytest.raises(error):
        select_alternative_branch(*args, scripted_pool=pool)
