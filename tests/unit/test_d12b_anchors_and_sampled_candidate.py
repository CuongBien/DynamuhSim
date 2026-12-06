"""D12b-MIX unit tests: interaction-event anchors (P2), 4a sampled candidate and the v2 profile (P3).

Anchor tests run the detector on synthetic natural trajectories (robot fixed at the origin,
native ticks every 50 ms). Each TC maps to one decided rule, all evaluated on the 10 Hz grid:

* TC1  trigger d(t) <= 3 m while approaching; late = early + 1 s
* TC2  "approaching" compares d(t) with d(t - 100 ms), not with the 50 ms tick before
* TC3  inside 3 m but not approaching -> no trigger
* TC4  receding, or never within 3 m -> no trigger
* TC5  threshold is inclusive (d = 3.0 m on a grid time)
* TC6  late anchor at or after the natural terminal is dropped with a reason
* TC7  early anchor at or after the natural terminal is dropped
* TC8  crossing before 2.0 s, trigger still holds at 2.0 s -> anchor 2.0 s,
       trigger_rule = already_within_at_min_history
* TC9  crossing before 2.0 s, trigger fails at 2.0 s -> no event,
       reason = insufficient_history_at_crossing
* TC10 one event per human
* TC11 merge against the event's FIRST anchor, never chained (0 / 0.7 / 1.4 s -> 2 events)
* TC12 merge window is strict (< 1 s)
* TC13 ticks with the human absent are ignored
* TC14 detection is deterministic
* TC15 AnchorContext contract
"""

from __future__ import annotations

from collections import Counter
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.dataset.action_branching import (
    AnchorContext,
    BranchCandidatePlan,
    MPPISampledCandidateRequest,
    NaturalReferenceTrajectory,
    build_branch_set_specs,
    detect_interaction_events,
    load_action_branching_config,
    make_mppi_sampled_candidate_plan,
    select_alternative_branch,
    select_mppi_sampled_candidate_index,
)
from narrow_nav.navigation import STRUCTURED_AND_NOMINAL_SAMPLE_COUNT

REPO_ROOT = Path(__file__).resolve().parents[2]
V1 = REPO_ROOT / "configs" / "dataset" / "action_branching_v1.yaml"
V2 = REPO_ROOT / "configs" / "dataset" / "action_branching_v2.yaml"
DT = 50_000_000
S = 1_000_000_000
N = 200  # 10 s of native ticks


@pytest.fixture(scope="module")
def cfg2():
    return load_action_branching_config(V2)


def _ref(humans: dict[str, list[tuple[float, float]]], *, n: int = N, terminal_tick: int | None = None):
    """Robot fixed at the origin; ``humans`` gives each human's XY per native tick."""
    last = n - 1 if terminal_tick is None else terminal_tick
    t = np.arange(last + 1, dtype=np.int64) * DT
    ids = tuple(humans)
    hxy = np.stack([np.asarray(humans[i][: last + 1], dtype=np.float64) for i in ids], axis=1)
    return NaturalReferenceTrajectory(
        time_ns=t,
        robot_xy=np.zeros((t.size, 2)),
        human_ids=ids,
        human_xy=hxy,
        terminal_time_ns=int(t[-1]),
        end_reason="test",
        status="terminated",
    )


def _track(fn) -> list[tuple[float, float]]:
    """Human on the x axis at x = fn(t) for every native tick ``t`` in seconds."""
    return [(fn(i * DT / S), 0.0) for i in range(N)]


def _approach(x0: float, speed: float = 1.0) -> list[tuple[float, float]]:
    return _track(lambda t: x0 - speed * t)


def _detect(cfg2, ref):
    return detect_interaction_events(
        ref,
        cfg2.anchor_policy,
        min_prefix_history_ns=cfg2.min_prefix_history_ns,
        grid_dt_ns=cfg2.dataset_grid_dt_ns,
    )


def test_tc01_trigger_on_grid_and_late_one_second_later(cfg2) -> None:
    # d(t) = 6.02 - t: d(3.0) = 3.02 > 3, d(3.1) = 2.92 <= 3 and < d(3.0) -> anchor 3.1 s.
    out = _detect(cfg2, _ref({"human_01": _approach(6.02)}))
    (ev,) = out["events"]
    assert ev.interaction_event_id == "event_000"
    m = ev.member_onsets[0]
    assert m["crossing_time_ns"] == 3_100_000_000
    assert m["trigger_rule"] == "threshold_crossing"
    assert m["crossing_distance_m"] <= 3.0
    assert ev.early_anchor_time_ns == 3_100_000_000
    assert ev.late_anchor_time_ns == 4_100_000_000
    assert ev.late_dropped_reason is None


def test_tc02_approach_compares_with_t_minus_100ms_not_50ms(cfg2) -> None:
    # Grid times sit at 2.5 m, the 50 ms ticks between them at 2.6 m: d(t) < d(t - 50 ms)
    # holds at every grid time, but d(t) == d(t - 100 ms), so the pair is not approaching.
    track = [(2.5 if i % 2 == 0 else 2.6, 0.0) for i in range(N)]
    out = _detect(cfg2, _ref({"human_01": track}))
    assert out["events"] == []
    assert out["per_human"][0]["status"] == "no_trigger"


def test_tc03_inside_threshold_but_not_approaching(cfg2) -> None:
    out = _detect(cfg2, _ref({"human_01": [(2.5, 0.0)] * N}))
    assert out["events"] == []
    assert out["per_human"][0]["status"] == "no_trigger"


@pytest.mark.parametrize(
    "track",
    [
        _track(lambda t: 2.0 + 0.5 * t),  # receding from 2 m
        [(5.0, 0.0)] * N,  # never within 3 m
    ],
    ids=["receding", "never_within"],
)
def test_tc04_receding_or_never_within(cfg2, track) -> None:
    out = _detect(cfg2, _ref({"human_01": track}))
    assert out["events"] == []
    assert out["per_human"][0]["status"] == "no_trigger"


def test_tc05_threshold_is_inclusive(cfg2) -> None:
    out = _detect(cfg2, _ref({"human_01": _approach(6.0)}))
    assert out["events"][0].early_anchor_time_ns == 3 * S
    assert out["events"][0].member_onsets[0]["crossing_distance_m"] == 3.0


def test_tc06_late_anchor_at_terminal_is_dropped(cfg2) -> None:
    # anchor 3.1 s, late 4.1 s, natural terminal exactly at 4.1 s.
    out = _detect(cfg2, _ref({"human_01": _approach(6.02)}, terminal_tick=82))
    (ev,) = out["events"]
    assert ev.early_anchor_time_ns == 3_100_000_000
    assert ev.late_anchor_time_ns is None
    assert ev.late_dropped_reason == "late_anchor_at_or_after_natural_terminal"
    roles = [a.anchor_role for a in ev.anchor_contexts("ep_00001", cfg2.anchor_policy)]
    assert roles == ["early"]


def test_tc07_early_anchor_at_terminal_is_dropped(cfg2) -> None:
    out = _detect(cfg2, _ref({"human_01": _approach(6.02)}, terminal_tick=62))  # terminal 3.1 s
    assert out["events"] == []
    row = out["per_human"][0]
    assert (row["status"], row["reason"]) == ("dropped", "anchor_at_or_after_natural_terminal")


def test_tc08_crossing_before_2s_still_within_at_2s(cfg2) -> None:
    # d(t) = 3.45 - t: crossing at 0.5 s (2.95 m); at 2.0 s d = 1.45 m < d(1.9 s) = 1.55 m.
    out = _detect(cfg2, _ref({"human_01": _approach(3.45)}))
    (ev,) = out["events"]
    m = ev.member_onsets[0]
    assert m["crossing_time_ns"] == 500_000_000
    assert m["trigger_rule"] == "already_within_at_min_history"
    assert ev.early_anchor_time_ns == 2 * S == cfg2.min_prefix_history_ns
    assert ev.late_anchor_time_ns == 3 * S
    row = out["per_human"][0]
    assert row["check_distance_m"] <= 3.0
    assert row["check_distance_m"] < row["check_previous_distance_m"]


@pytest.mark.parametrize(
    "track",
    [
        _track(lambda t: 3.45 - min(t, 1.5)),  # approaches, then stands still from 1.5 s
        _track(lambda t: 3.45 - t if t <= 0.6 else 2.85 + (t - 0.6)),  # turns back beyond 3 m
    ],
    ids=["stopped_before_2s", "receded_beyond_3m"],
)
def test_tc09_crossing_before_2s_not_holding_at_2s(cfg2, track) -> None:
    out = _detect(cfg2, _ref({"human_01": track}))
    assert out["events"] == []
    row = out["per_human"][0]
    assert row["crossing_time_ns"] == 500_000_000
    assert (row["status"], row["reason"]) == ("dropped", "insufficient_history_at_crossing")


def test_tc10_one_event_per_human_even_if_it_approaches_twice(cfg2) -> None:
    track = _approach(6.02)[:70] + [(2.97 + 0.1 * i, 0.0) for i in range(40)]
    track += [(6.97 - 0.1 * i, 0.0) for i in range(N - 110)]
    out = _detect(cfg2, _ref({"human_01": track}))
    assert len(out["events"]) == 1


def test_tc11_merge_against_first_anchor_not_chained(cfg2) -> None:
    # Triggers at 0 / +0.7 / +1.4 s (3.0, 3.7, 4.4 s). Against the first anchor: 0.7 < 1 joins,
    # 1.4 >= 1 starts a new event. Chaining (0.7 after 0.7) would wrongly give one event.
    humans = {
        "human_01": _approach(5.99),  # 3.0 s
        "human_02": _approach(6.69),  # 3.7 s
        "human_03": _approach(7.39),  # 4.4 s
    }
    out = _detect(cfg2, _ref(humans))
    anchors = {r["entity_id"]: r["early_anchor_time_ns"] for r in out["per_human"]}
    assert anchors == {"human_01": 3 * S, "human_02": 3_700_000_000, "human_03": 4_400_000_000}
    events = out["events"]
    assert [e.member_entity_ids for e in events] == [("human_01", "human_02"), ("human_03",)]
    assert [e.early_anchor_time_ns for e in events] == [3 * S, 4_400_000_000]


def test_tc12_merge_window_is_strict(cfg2) -> None:
    humans = {
        "human_01": _approach(6.02),  # 3.1 s
        "human_02": _approach(6.82),  # 3.9 s: 0.8 s after 3.1 s -> merged
        "human_03": _approach(7.12),  # 4.2 s: 1.1 s after 3.1 s -> new event
        "human_04": _approach(8.12),  # 5.2 s: exactly 1.0 s after 4.2 s -> new event
    }
    out = _detect(cfg2, _ref(humans))
    events = out["events"]
    assert [e.interaction_event_id for e in events] == ["event_000", "event_001", "event_002"]
    assert [e.member_entity_ids for e in events] == [
        ("human_01", "human_02"),
        ("human_03",),
        ("human_04",),
    ]
    assert [e.early_anchor_time_ns for e in events] == [3_100_000_000, 4_200_000_000, 5_200_000_000]


def test_tc13_absent_human_ticks_are_ignored(cfg2) -> None:
    # Present from 3.5 s at 2.9 m: d(3.4 s) is missing, so the first trigger is 3.6 s.
    track = [(np.nan, np.nan)] * 70 + [(2.9 - i * DT / S, 0.0) for i in range(N - 70)]
    out = _detect(cfg2, _ref({"human_01": track}))
    assert out["events"][0].early_anchor_time_ns == 3_600_000_000


def test_tc14_detection_is_deterministic(cfg2) -> None:
    humans = {"human_01": _approach(6.02), "human_02": _approach(6.82)}
    a = _detect(cfg2, _ref(humans))
    b = _detect(cfg2, _ref(humans))
    assert [e.to_dict() for e in a["events"]] == [e.to_dict() for e in b["events"]]
    assert a["per_human"] == b["per_human"]


def test_tc15_anchor_context_contract() -> None:
    AnchorContext("ep_00001", "event_000", "early", 3 * S, 3 * S, ("human_01",), "p")
    AnchorContext("ep_00001", "event_000", "late", 4 * S, 3 * S, ("human_01",), "p")
    with pytest.raises(ContractError):
        AnchorContext("ep_00001", "event_000", "early", 4 * S, 3 * S, ("human_01",), "p")
    with pytest.raises(ContractError):
        AnchorContext("ep_00001", "event_000", "late", 3 * S, 3 * S, ("human_01",), "p")
    with pytest.raises(ContractError):
        AnchorContext("ep_00001", "event_000", "middle", 3 * S, 3 * S, ("human_01",), "p")


# ---- 4a mppi_sampled_candidate -------------------------------------------------------------

B = 128


def test_sampled_index_never_structured_or_nominal() -> None:
    rng = np.random.default_rng(0)
    for seed in range(2000):
        feas = rng.random(B) < 0.3
        pick = select_mppi_sampled_candidate_index(feas, seed=seed, include_structured_candidates=True)
        assert pick["candidate_index"] >= STRUCTURED_AND_NOMINAL_SAMPLE_COUNT == 8
        if pick["fallback_to_all_random_samples"]:
            assert not feas[8:].any()
        else:
            assert feas[pick["candidate_index"]]


def test_sampled_index_uniform_over_feasible_random_samples() -> None:
    feas = np.zeros(B, dtype=bool)
    feas[[0, 3, 7]] = True  # structured / nominal: never eligible
    feas[[10, 20, 30, 40]] = True
    counts = Counter(
        select_mppi_sampled_candidate_index(feas, seed=s, include_structured_candidates=True)[
            "candidate_index"
        ]
        for s in range(4000)
    )
    assert set(counts) == {10, 20, 30, 40}
    assert all(abs(c - 1000) <= 4 * np.sqrt(4000 * 0.25 * 0.75) for c in counts.values())


def test_sampled_index_falls_back_to_all_random_samples() -> None:
    feas = np.zeros(B, dtype=bool)
    feas[:8] = True  # only structured / nominal feasible
    picks = {
        select_mppi_sampled_candidate_index(feas, seed=s, include_structured_candidates=True)[
            "candidate_index"
        ]
        for s in range(5000)
    }
    assert min(picks) >= 8
    assert len(picks) == B - 8
    pick = select_mppi_sampled_candidate_index(feas, seed=1, include_structured_candidates=True)
    assert pick["fallback_to_all_random_samples"] is True
    assert pick["eligible_count"] == B - 8
    assert pick["candidate_feasible"] is False


def test_sampled_index_without_structured_candidates_uses_whole_batch() -> None:
    feas = np.zeros(16, dtype=bool)
    feas[2] = True
    pick = select_mppi_sampled_candidate_index(feas, seed=7, include_structured_candidates=False)
    assert pick["candidate_index"] == 2
    with pytest.raises(ContractError):
        select_mppi_sampled_candidate_index(np.ones(8, bool), seed=0, include_structured_candidates=True)


def _stub_plan(feasible: np.ndarray):
    rng = np.random.default_rng(1)
    samples = rng.normal(size=(B, 30, 3))
    weights = np.zeros(B)
    weights[5] = 1.0  # all weight on a structured sample: must not matter
    return SimpleNamespace(
        plan_id="plan_anchor",
        model_dt_s=0.1,
        sampled_controls=samples,
        candidate_weights=weights,
        action_feasibility_mask=feasible,
        optimizer_executed=True,
    )


def _sel(kind: str):
    pool = ("scripted_slow", "scripted_lateral_left", "scripted_lateral_right", "scripted_turn_left")
    for i in range(100):
        s = select_alternative_branch(f"ep_{i:05d}", "event_000", "early", scripted_pool=pool)
        if s.alternative_kind == kind:
            return s
    raise AssertionError(kind)


def test_sampled_candidate_plan_freezes_one_executable_sample(cfg2) -> None:
    feas = np.zeros(B, dtype=bool)
    feas[[9, 50, 77]] = True
    plan_stub = _stub_plan(feas)
    sel = _sel("4a")
    plan = make_mppi_sampled_candidate_plan(
        plan_stub, cfg2, sel, include_structured_candidates=True
    )
    idx = plan.alternative_selection["candidate_index"]
    assert idx in (9, 50, 77)
    np.testing.assert_array_equal(plan.proposed_10hz_controls, plan_stub.sampled_controls[idx])
    assert plan.branch_name == "mppi_sampled_candidate"
    assert plan.candidate_source_kind == "mppi_sampled"
    assert plan.candidate_source == "anchor_mppi_sampled_control_sequence"
    assert plan.known_before_anchor is True
    assert plan.safety_shield_active is True
    assert plan.source_anchor_plan_id == "plan_anchor"
    assert plan.alternative_selection["alternative_kind"] == "4a"
    assert plan.alternative_selection["candidate_sampling_seed"] == sel.candidate_sampling_seed
    assert plan.alternative_selection["candidate_mppi_weight"] == 0.0
    again = make_mppi_sampled_candidate_plan(plan_stub, cfg2, sel, include_structured_candidates=True)
    assert again.candidate_id == plan.candidate_id


def test_sampled_candidate_plan_rejects_bad_inputs(cfg2) -> None:
    feas = np.ones(B, dtype=bool)
    with pytest.raises(ContractError):
        make_mppi_sampled_candidate_plan(
            _stub_plan(feas), cfg2, _sel("4b"), include_structured_candidates=True
        )
    bad = _stub_plan(feas)
    bad.sampled_controls = bad.sampled_controls[:, :20, :]
    with pytest.raises(ContractError):
        make_mppi_sampled_candidate_plan(bad, cfg2, _sel("4a"), include_structured_candidates=True)
    idle = _stub_plan(feas)
    idle.optimizer_executed = False
    with pytest.raises(ContractError):
        make_mppi_sampled_candidate_plan(idle, cfg2, _sel("4a"), include_structured_candidates=True)


# ---- v2 profile and branch set --------------------------------------------------------------


def test_branch_set_has_four_branches(cfg2) -> None:
    for kind in ("4a", "4b"):
        sel = _sel(kind)
        specs, got = build_branch_set_specs(
            cfg2,
            logical_episode_id=sel.logical_episode_id,
            interaction_event_id=sel.interaction_event_id,
            anchor_role=sel.anchor_role,
        )
        assert got == sel
        assert len(specs) == cfg2.branch_set.k == 4
        names = [s.branch_name for s in specs]
        assert names[:3] == ["natural_closed_loop_mppi", "scripted_advance", "scripted_stop"]
        if kind == "4a":
            assert isinstance(specs[3], MPPISampledCandidateRequest)
        else:
            assert isinstance(specs[3], BranchCandidatePlan)
            assert names[3] == sel.scripted_profile
        assert len(set(names)) == 4


def test_v1_profile_has_no_branch_set() -> None:
    cfg1 = load_action_branching_config(V1)
    assert cfg1.anchor_policy is None and cfg1.branch_set is None
    with pytest.raises(ConfigurationError):
        build_branch_set_specs(
            cfg1, logical_episode_id="ep_00001", interaction_event_id="event_000", anchor_role="early"
        )


def test_v2_profile_values(cfg2) -> None:
    a, b = cfg2.anchor_policy, cfg2.branch_set
    assert cfg2.config_schema_version == 2
    assert (a.distance, a.threshold_m, a.require_approaching) == ("center_to_center_xy", 3.0, True)
    assert (a.merge_window_ns, a.late_offset_ns) == (S, S)
    assert a.trigger_grid == "dataset_grid_10hz"
    assert a.approach_rule == "distance_strictly_decreasing_on_10hz_grid"
    assert a.insufficient_history_policy == "check_at_min_history"
    assert a.one_event_per_human and a.same_rule_all_cards and a.require_full_history
    assert b.scripted_pool == (
        "scripted_slow",
        "scripted_lateral_left",
        "scripted_lateral_right",
        "scripted_turn_left",
    )
    assert cfg2.stress_test_safety_disabled is False
    assert cfg2.safety_shield_active_on_interventions is True
    # v2 copies the v1 timing, conditioning and scripted profiles unchanged.
    cfg1 = load_action_branching_config(V1)
    for field in (
        "native_control_dt_ns",
        "dataset_grid_dt_ns",
        "min_prefix_history_ns",
        "branch_horizon_ns",
        "command_hold_convention",
        "applied_match_tolerance_l2",
        "primary_objective",
        "scripted_profiles",
    ):
        assert getattr(cfg2, field) == getattr(cfg1, field), field


@pytest.mark.parametrize(
    ("old", "new"),
    [
        ("schema_version: 2", "schema_version: 3"),
        (
            "approach_rule: distance_strictly_decreasing_on_10hz_grid",
            "approach_rule: distance_strictly_decreasing_between_native_ticks",
        ),
        ("trigger_grid: dataset_grid_10hz", "trigger_grid: native_50ms"),
        ("insufficient_history_policy: check_at_min_history", "insufficient_history_policy: drop"),
        ("rule: uniform_over_feasible_random_samples", "rule: importance_weighted"),
        ("fixed_branches: [natural_closed_loop_mppi, scripted_advance, scripted_stop]",
         "fixed_branches: [natural_closed_loop_mppi, scripted_advance]"),
        ("scripted_pool: [scripted_slow,", "scripted_pool: [scripted_unknown,"),
        ("require_approaching: true", "require_approaching: false"),
    ],
)
def test_v2_loader_rejects_unimplemented_rules(tmp_path: Path, old: str, new: str) -> None:
    text = V2.read_text(encoding="utf-8")
    assert text.count(old) == 1, old
    path = tmp_path / "bad.yaml"
    path.write_text(text.replace(old, new), encoding="utf-8")
    with pytest.raises(ConfigurationError):
        load_action_branching_config(path)


def test_v1_loader_rejects_v2_blocks(tmp_path: Path) -> None:
    v2 = V2.read_text(encoding="utf-8")
    path = tmp_path / "v1_with_anchor.yaml"
    path.write_text(V1.read_text(encoding="utf-8") + v2[v2.index("anchor_policy:") :], encoding="utf-8")
    with pytest.raises(ConfigurationError):
        load_action_branching_config(path)
