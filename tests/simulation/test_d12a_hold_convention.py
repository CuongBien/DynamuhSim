"""D12a native verification of ``hold_100ms_two_50ms_subticks`` (D12A-02 ... D12A-06).

Each test maps to one check of the researcher decision register entry ``D12a``:

* H1  timing constants (D12A-02 TC1)
* H4  which two 50 ms subticks build each 10 Hz interval (D12A-02 TC2)
* H7  anchor alignment (D12A-02 TC3)
* H2/H3/H5 command hold and aggregation (D12A-03)
* H6  no future leakage from later candidate rows (D12A-04)
* H8/H9 terminal truncation and half-interval shield (D12A-05)
* H10 unified MPPI horizon without extension (D12A-06)

Branches run on native MuJoCo through the public ``execute_branch_family`` API. Spies wrap
``aggregate_action_interval``, ``_execute_single_branch_from_reset`` and
``MPPIBaselineController.plan`` and call straight through, so behaviour is unchanged.
Evidence JSON goes to ``runs/task_d12a_local/evidence/``.
"""

from __future__ import annotations

import dataclasses
import json
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import numpy as np
import pytest

import narrow_nav.dataset.action_branching as ab
from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.dataset.action_branching import (
    BranchCandidatePlan,
    load_action_branching_config,
    make_mppi_selected_candidate_plan,
    make_natural_closed_loop_spec,
    make_scripted_candidate_plan,
)
from narrow_nav.navigation import MPPIBaselineController, load_mppi_baseline_config
from tests.simulation.test_action_branching_09_09 import (
    BRANCH_CFG_PATH,
    MPPI_CFG_PATH,
    REPO_ROOT,
    _build_branch_sim_cfg,
    _get_case,
)

EVIDENCE_DIR = REPO_ROOT / "runs" / "task_d12a_local" / "evidence"
ANCHOR_NS = 2_000_000_000
GRID_NS = 100_000_000
NATIVE_NS = 50_000_000
TOL = 1e-12
H6_CUT_STEPS = (5, 14, 25)


def _write_evidence(name: str, payload: dict[str, Any]) -> None:
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    (EVIDENCE_DIR / f"{name}.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )


@dataclasses.dataclass
class _Spy:
    current: str | None = None
    # branch_name -> list of (kind, subticks, interval_start_ns, interval_end_ns)
    agg: dict[str, list[tuple[str, tuple[Any, ...], int, int]]] = dataclasses.field(
        default_factory=dict
    )
    # branch_name -> list of (planning_timestamp_ns, selected shape, optimized shape, model_dt_s)
    plans: dict[str, list[tuple[int, tuple[int, ...], tuple[int, ...], float]]] = (
        dataclasses.field(default_factory=dict)
    )
    last_plan: dict[str, Any] = dataclasses.field(default_factory=dict)


def _run_family_with_spies(sim_cfg: Any, *, family_id: str, specs: list[Any], seed: int) -> tuple[dict[str, Any], _Spy]:
    branch_cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi_cfg = load_mppi_baseline_config(MPPI_CFG_PATH)
    spy = _Spy()
    real_single = ab._execute_single_branch_from_reset
    real_agg = ab.aggregate_action_interval
    real_plan = MPPIBaselineController.plan

    def single(*args: Any, candidate_spec: Any, **kwargs: Any) -> dict[str, Any]:
        name = candidate_spec if isinstance(candidate_spec, str) else candidate_spec.branch_name
        spy.current = name
        spy.agg[name] = []
        spy.plans[name] = []
        try:
            return real_single(*args, candidate_spec=candidate_spec, **kwargs)
        finally:
            spy.current = None

    def agg(subticks: Any, t0: int, t1: int, **kwargs: Any) -> Any:
        calls = spy.agg[spy.current]  # type: ignore[index]
        kind = "limited" if len(calls) % 2 == 0 else "executed"
        calls.append((kind, tuple(subticks), t0, t1))
        return real_agg(subticks, t0, t1, **kwargs)

    def plan(self: Any, view: Any) -> Any:
        res = real_plan(self, view)
        if spy.current is not None:
            spy.plans[spy.current].append(
                (
                    int(res.planning_timestamp_ns),
                    tuple(np.shape(res.selected_control_sequence)),
                    tuple(np.shape(res.optimized_controls)),
                    float(res.model_dt_s),
                )
            )
            spy.last_plan[spy.current] = res
        return res

    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(ab, "_execute_single_branch_from_reset", single)
        mp.setattr(ab, "aggregate_action_interval", agg)
        mp.setattr(MPPIBaselineController, "plan", plan)
        fam = ab.execute_branch_family(
            sim_cfg,
            branch_family_id=family_id,
            split="train",
            episode_seed=seed,
            mppi_seed=100000 + seed,
            anchor_time_ns=ANCHOR_NS,
            human_backend_id="orca",
            mppi_cfg=mppi_cfg,
            branch_cfg=branch_cfg,
            branch_specs=specs,
            include_depth=False,
        )
    return fam, spy


def _w120_sim_cfg() -> Any:
    # Same fixture as 09.09 T03: tight 1.2 m corridor, ORCA H2, shield engages.
    return _build_branch_sim_cfg(
        _get_case("fa_head_on_w120"),
        backend_id="orca",
        episode_seed=90903,
        reaction_class="H2",
        variant="steady",
        include_depth=False,
    )


@pytest.fixture(scope="module")
def hold_family() -> Iterator[tuple[dict[str, Any], _Spy]]:
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    specs: list[Any] = [
        make_scripted_candidate_plan("scripted_advance", cfg),
        make_scripted_candidate_plan("scripted_lateral_left", cfg),
        make_scripted_candidate_plan("scripted_turn_left", cfg),
        make_scripted_candidate_plan("scripted_lateral_right", cfg),
        make_natural_closed_loop_spec(),
        "mppi_selected_open_loop",
    ]
    yield _run_family_with_spies(_w120_sim_cfg(), family_id="fam_d12a_hold", specs=specs, seed=90903)


# Goal-reached fixtures from 09.09 T09 (goal x = -1.10 m) and a copy with goal x = -1.06 m
# whose terminal falls after an odd number of 50 ms subticks, so one interval has one subtick.
TERMINAL_GOAL_X = {"even": -1.10, "odd": -1.06}


@pytest.fixture(scope="module")
def terminal_families() -> Iterator[dict[str, tuple[dict[str, Any], _Spy]]]:
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    out: dict[str, tuple[dict[str, Any], _Spy]] = {}
    for tag, goal_x in TERMINAL_GOAL_X.items():
        sim_cfg = _build_branch_sim_cfg(
            _get_case("fa_head_on_w210"),
            backend_id="orca",
            episode_seed=90911,
            reaction_class="H1",
            variant="steady",
            include_depth=False,
            goal_override_xy=[goal_x, -0.36],
            human_start_override=[3.8, 0.6, -3.14159265],
        )
        out[tag] = _run_family_with_spies(
            sim_cfg,
            family_id=f"fam_d12a_terminal_{tag}",
            specs=[make_scripted_candidate_plan("scripted_advance", cfg)],
            seed=90911,
        )
    yield out


def _branch(fam: dict[str, Any], name: str) -> dict[str, Any]:
    for b in fam["branches"]:
        if b["branch_name"] == name:
            return b
    raise KeyError(name)


def _limited_calls(spy: _Spy, name: str) -> list[tuple[str, tuple[Any, ...], int, int]]:
    return [c for c in spy.agg[name] if c[0] == "limited"]


# --------------------------------------------------------------------------- D12A-02


def test_d12a_02_tc1_h1_timing_constants() -> None:
    """H1: two 50 ms subticks per 10 Hz interval; dt constants agree across configs."""
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    mppi = load_mppi_baseline_config(MPPI_CFG_PATH)
    sim_cfg = _w120_sim_cfg()
    assert cfg.command_hold_convention == "hold_100ms_two_50ms_subticks"
    assert cfg.subticks_per_10hz_interval == 2
    assert cfg.native_control_dt_ns == round(mppi.control_dt_s * 1e9)
    assert cfg.native_control_dt_ns == int(sim_cfg.simulation.control_dt_ns)
    assert cfg.dataset_grid_dt_ns == round(mppi.model_dt_s * 1e9)
    _write_evidence(
        "d12a_02_tc1_h1",
        {
            "status": "PASS",
            "subticks_per_10hz_interval": cfg.subticks_per_10hz_interval,
            "native_control_dt_ns": cfg.native_control_dt_ns,
            "mppi_control_dt_s": mppi.control_dt_s,
            "simulation_control_dt_ns": int(sim_cfg.simulation.control_dt_ns),
            "dataset_grid_dt_ns": cfg.dataset_grid_dt_ns,
            "mppi_model_dt_s": mppi.model_dt_s,
        },
    )


def test_d12a_02_tc2_h4_interval_slices(hold_family: tuple[dict[str, Any], _Spy]) -> None:
    """H4: interval k is aggregated from subticks 2k and 2k+1 inside [anchor+k·100ms, anchor+(k+1)·100ms)."""
    fam, spy = hold_family
    checked: dict[str, int] = {}
    for name in ("scripted_advance", "scripted_lateral_left", "scripted_turn_left", "scripted_lateral_right"):
        b = _branch(fam, name)
        valid = b["future_10hz"]["valid_horizon_mask"]
        limited_50 = b["post_native_50ms"]["limited"]
        calls = _limited_calls(spy, name)
        assert len(calls) == int(valid.sum())
        for k, (_, subs, t0, t1) in enumerate(calls):
            lo = ANCHOR_NS + k * GRID_NS
            hi = ANCHOR_NS + (k + 1) * GRID_NS
            assert (t0, t1) == (lo, hi)
            assert len(subs) == 2
            idx = [(s.start_time_ns - ANCHOR_NS) // NATIVE_NS for s in subs]
            assert idx == [2 * k, 2 * k + 1]
            for j, s in zip(idx, subs, strict=True):
                assert lo <= s.start_time_ns < hi
                assert s.end_time_ns - s.start_time_ns == NATIVE_NS
                row = np.array([s.linear_x_mps, s.linear_y_mps, s.angular_z_radps])
                assert row.tobytes() == limited_50[j].tobytes()
            assert subs[1].end_time_ns == hi
        checked[name] = len(calls)
    _write_evidence("d12a_02_tc2_h4", {"status": "PASS", "intervals_checked": checked})


def test_d12a_02_tc3_h7_anchor_alignment(hold_family: tuple[dict[str, Any], _Spy]) -> None:
    """H7: anchor on the 100 ms grid; the first branch subtick starts exactly at the anchor."""
    fam, spy = hold_family
    b = _branch(fam, "scripted_advance")
    assert b["anchor_time_ns"] % 100_000_000 == 0
    first = _limited_calls(spy, "scripted_advance")[0][1][0]
    assert first.start_time_ns == b["anchor_time_ns"]
    _write_evidence(
        "d12a_02_tc3_h7",
        {
            "status": "PASS",
            "anchor_time_ns": b["anchor_time_ns"],
            "first_subtick_start_ns": first.start_time_ns,
        },
    )


# --------------------------------------------------------------------------- D12A-03

D12A_03_BRANCHES = ("scripted_advance", "scripted_lateral_left", "scripted_turn_left")


def test_d12a_03_tc1_h2_requested_equals_proposed(hold_family: tuple[dict[str, Any], _Spy]) -> None:
    """H2: on non-shielded intervals both 50 ms requested commands equal proposed[k]."""
    fam, _ = hold_family
    summary: dict[str, dict[str, Any]] = {}
    for name in D12A_03_BRANCHES:
        b = _branch(fam, name)
        f10 = b["future_10hz"]
        req = b["post_native_50ms"]["requested"]
        prop = f10["proposed_candidate_10hz"]
        n_checked = 0
        max_err = 0.0
        for k in np.flatnonzero(f10["valid_horizon_mask"]):
            if f10["safety_intervened_10hz_mask"][k]:
                continue
            for j in (2 * k, 2 * k + 1):
                err = float(np.max(np.abs(req[j] - prop[k])))
                max_err = max(max_err, err)
                assert err <= TOL
            n_checked += 1
        summary[name] = {"non_shield_intervals_checked": n_checked, "max_abs_err": max_err}
    _write_evidence("d12a_03_tc1_h2", {"status": "PASS", "branches": summary})


def test_d12a_03_tc2_h3_requested_constant_within_interval(hold_family: tuple[dict[str, Any], _Spy]) -> None:
    """H3: requested never changes between the two subticks of one interval."""
    fam, _ = hold_family
    violations: dict[str, int] = {}
    for name in D12A_03_BRANCHES:
        b = _branch(fam, name)
        req = b["post_native_50ms"]["requested"]
        ks = np.flatnonzero(b["future_10hz"]["valid_horizon_mask"])
        violations[name] = int(sum(not np.array_equal(req[2 * k], req[2 * k + 1]) for k in ks))
    assert all(v == 0 for v in violations.values()), violations
    _write_evidence("d12a_03_tc2_h3", {"status": "PASS", "violations": violations})


def test_d12a_03_tc3_h5_interval_mean(hold_family: tuple[dict[str, Any], _Spy]) -> None:
    """H5: 10 Hz applied/executed equal the mean of their two 50 ms subticks."""
    fam, _ = hold_family
    summary: dict[str, dict[str, float]] = {}
    for name in D12A_03_BRANCHES:
        b = _branch(fam, name)
        f10 = b["future_10hz"]
        nat = b["post_native_50ms"]
        ks = np.flatnonzero(f10["valid_horizon_mask"])
        err_app = max(
            float(np.max(np.abs(f10["applied_limited_10hz"][k] - 0.5 * (nat["limited"][2 * k] + nat["limited"][2 * k + 1]))))
            for k in ks
        )
        err_exe = max(
            float(np.max(np.abs(f10["executed_realized_10hz"][k] - 0.5 * (nat["executed"][2 * k] + nat["executed"][2 * k + 1]))))
            for k in ks
        )
        assert err_app <= TOL and err_exe <= TOL
        summary[name] = {"max_abs_err_applied": err_app, "max_abs_err_executed": err_exe}
    _write_evidence("d12a_03_tc3_h5", {"status": "PASS", "branches": summary})


# --------------------------------------------------------------------------- D12A-04


@pytest.fixture(scope="module")
def h6_family() -> Iterator[dict[str, Any]]:
    """Base scripted_lateral_right plus copies whose rows after k come from scripted_turn_left."""
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    base = make_scripted_candidate_plan("scripted_lateral_right", cfg)
    other = make_scripted_candidate_plan("scripted_turn_left", cfg)
    assert base.proposed_10hz_controls is not None and other.proposed_10hz_controls is not None
    specs: list[Any] = [base]
    for k in H6_CUT_STEPS:
        seq = base.proposed_10hz_controls.copy()
        seq[k + 1 :] = other.proposed_10hz_controls[k + 1 :]
        assert np.all(np.any(seq[k + 1 :] != base.proposed_10hz_controls[k + 1 :], axis=1))
        waits = base.intentional_wait_10hz[: k + 1] + other.intentional_wait_10hz[k + 1 :]
        specs.append(
            BranchCandidatePlan(
                candidate_id=f"scripted:h6_future_replaced_after_k{k}",
                branch_name=f"h6_cut_k{k}",
                data_regime="interventional_counterfactual",
                candidate_source="scripted_profile:scripted_lateral_right_future_replaced",
                proposed_10hz_controls=seq,
                intentional_wait_10hz=waits,
                known_before_anchor=True,
            )
        )
    fam, _ = _run_family_with_spies(_w120_sim_cfg(), family_id="fam_d12a_h6", specs=specs, seed=90903)
    yield fam


def _future_arrays_prefix(f10: dict[str, Any], k: int) -> dict[str, bytes]:
    n = k + 1
    out: dict[str, bytes] = {
        "timestamps_ns": np.asarray(f10["timestamps_ns"][:n]).tobytes(),
        "proposed_candidate_10hz": np.asarray(f10["proposed_candidate_10hz"][:n]).tobytes(),
    }
    for key in (
        "valid_horizon_mask",
        "applied_limited_10hz",
        "executed_realized_10hz",
        "safety_intervened_10hz_mask",
        "applied_matches_candidate_mask",
        "intrainterval_change_mask",
        "future_robot_pose_10hz",
        "future_human_states_10hz",
        "future_human_valid_mask",
    ):
        out[key] = np.ascontiguousarray(f10[key][:n]).tobytes()
    for key in ("applied_vs_proposed_l2_10hz", "applied_vs_proposed_abs_err_10hz"):
        if key in f10:  # D12A-08 fields, when present
            out[key] = np.ascontiguousarray(f10[key][:n]).tobytes()
    m1 = f10["m1_human_trajectory_target"]
    out["m1_values"] = np.ascontiguousarray(m1["values"][:n]).tobytes()
    out["m1_mask"] = np.ascontiguousarray(m1["mask"][:n]).tobytes()
    return out


@pytest.mark.parametrize("k", H6_CUT_STEPS)
def test_d12a_04_h6_no_future_leak(h6_family: dict[str, Any], k: int) -> None:
    """H6: replacing proposed[k+1:] leaves 50 ms commands and future_10hz labels of steps 0..k bit-exact."""
    base = _branch(h6_family, "scripted_lateral_right")
    alt = _branch(h6_family, f"h6_cut_k{k}")
    assert base["future_10hz"]["valid_horizon_mask"][: k + 1].all()
    n_sub = 2 * (k + 1)
    for key in ("requested", "filtered", "limited", "executed", "safety_override_mask"):
        a = np.ascontiguousarray(base["post_native_50ms"][key][:n_sub])
        b = np.ascontiguousarray(alt["post_native_50ms"][key][:n_sub])
        assert a.tobytes() == b.tobytes(), key
    assert base["post_native_50ms"]["safety_override_reasons"][:n_sub] == alt["post_native_50ms"]["safety_override_reasons"][:n_sub]
    fa = _future_arrays_prefix(base["future_10hz"], k)
    fb = _future_arrays_prefix(alt["future_10hz"], k)
    mismatched = [key for key in fa if fa[key] != fb[key]]
    assert not mismatched, mismatched
    # The edit must actually change the branch after k (otherwise the test proves nothing).
    diverged_after = not np.array_equal(
        base["post_native_50ms"]["requested"][n_sub:], alt["post_native_50ms"]["requested"][n_sub:]
    )
    assert diverged_after
    _write_evidence(
        f"d12a_04_h6_k{k}",
        {
            "status": "PASS",
            "k": k,
            "native_subticks_compared": n_sub,
            "future_10hz_keys_compared": sorted(fa),
            "requested_diverges_after_k": diverged_after,
        },
    )


# --------------------------------------------------------------------------- D12A-05


def test_d12a_05_tc1_h8_no_single_subtick_interval(
    terminal_families: dict[str, tuple[dict[str, Any], _Spy]],
) -> None:
    """H8: a branch that ends mid-horizon never builds a valid interval from one subtick."""
    summary: dict[str, dict[str, Any]] = {}
    for tag, (fam, spy) in terminal_families.items():
        b = _branch(fam, "scripted_advance")
        f10 = b["future_10hz"]
        n_valid = int(f10["valid_step_count"])
        n_post_subticks = int(b["post_native_50ms"]["limited"].shape[0])
        assert b["end_reason"] == "goal_reached" and 1 <= n_valid < 30
        calls = spy.agg["scripted_advance"]
        assert len(calls) == 2 * n_valid
        assert all(len(subs) == 2 for _, subs, _, _ in calls)
        assert n_valid == n_post_subticks // 2
        summary[tag] = {
            "goal_x_m": TERMINAL_GOAL_X[tag],
            "end_reason": b["end_reason"],
            "valid_10hz_steps": n_valid,
            "post_anchor_native_subticks": n_post_subticks,
            "trailing_single_subtick_dropped": n_post_subticks % 2 == 1,
        }
    # The odd fixture must really leave one lone subtick, or the guard is untested.
    assert summary["odd"]["trailing_single_subtick_dropped"] is True
    _write_evidence("d12a_05_tc1_h8", {"status": "PASS", "fixtures": summary})


def test_d12a_05_tc2_h8_post_terminal_nan(
    terminal_families: dict[str, tuple[dict[str, Any], _Spy]],
) -> None:
    """H8: every step after terminal is invalid and NaN in every float label."""
    summary: dict[str, dict[str, Any]] = {}
    for tag, (fam, _) in terminal_families.items():
        f10 = _branch(fam, "scripted_advance")["future_10hz"]
        n = int(f10["valid_step_count"])
        assert not f10["valid_horizon_mask"][n:].any()
        float_keys = [
            "applied_limited_10hz",
            "executed_realized_10hz",
            "future_robot_pose_10hz",
            "future_human_states_10hz",
        ]
        float_keys += [
            k for k in ("applied_vs_proposed_l2_10hz", "applied_vs_proposed_abs_err_10hz") if k in f10
        ]
        for key in float_keys:
            assert np.isnan(f10[key][n:]).all(), (tag, key)
        assert np.isnan(f10["m1_human_trajectory_target"]["values"][n:]).all()
        assert not f10["applied_matches_candidate_mask"][n:].any()
        assert not f10["future_human_valid_mask"][n:].any()
        summary[tag] = {
            "valid_10hz_steps": n,
            "post_terminal_steps": 30 - n,
            "nan_keys": float_keys + ["m1_values"],
        }
    _write_evidence("d12a_05_tc2_h8", {"status": "PASS", "fixtures": summary})


def test_d12a_05_tc3_h9_half_interval_shield(
    hold_family: tuple[dict[str, Any], _Spy],
    terminal_families: dict[str, tuple[dict[str, Any], _Spy]],
) -> None:
    """H9: an interval where the shield acts on only one of two subticks is shield-flagged and unmatched."""
    cases: list[dict[str, Any]] = []
    for fam, _ in (hold_family, *terminal_families.values()):
        for b in fam["branches"]:
            f10 = b["future_10hz"]
            if f10["proposed_candidate_10hz"] is None:
                continue
            ov = b["post_native_50ms"]["safety_override_mask"]
            for k in np.flatnonzero(f10["valid_horizon_mask"]):
                if bool(ov[2 * k]) != bool(ov[2 * k + 1]):
                    cases.append(
                        {
                            "branch": b["branch_name"],
                            "k": int(k),
                            "subtick_shield": [bool(ov[2 * k]), bool(ov[2 * k + 1])],
                            "safety_intervened_10hz": bool(f10["safety_intervened_10hz_mask"][k]),
                            "applied_matches_candidate": bool(f10["applied_matches_candidate_mask"][k]),
                        }
                    )
    if not cases:
        _write_evidence("d12a_05_tc3_h9", {"status": "SKIP", "reason": "no half-shield interval in fixtures"})
        pytest.skip("no interval with the shield on exactly one of two subticks in the D12a fixtures")
    for c in cases:
        assert c["safety_intervened_10hz"] is True, c
        assert c["applied_matches_candidate"] is False, c
    _write_evidence("d12a_05_tc3_h9", {"status": "PASS", "half_shield_intervals": cases})


# --------------------------------------------------------------------------- D12A-06


def test_d12a_06_tc1_h10_natural_mppi_horizon(hold_family: tuple[dict[str, Any], _Spy]) -> None:
    """H10: every natural closed-loop MPPI plan has 30 steps of 100 ms."""
    _, spy = hold_family
    plans = spy.plans["natural_closed_loop_mppi"]
    post_anchor = [p for p in plans if p[0] >= ANCHOR_NS]
    assert len(post_anchor) >= 60
    for _, sel_shape, opt_shape, model_dt in plans:
        assert sel_shape == (30, 3)
        assert opt_shape == (30, 3)
        assert round(model_dt * 1e9) == GRID_NS
    _write_evidence(
        "d12a_06_tc1_h10",
        {
            "status": "PASS",
            "plans_checked": len(plans),
            "post_anchor_plans": len(post_anchor),
            "selected_control_sequence_shape": [30, 3],
            "model_dt_ns": GRID_NS,
        },
    )


def test_d12a_06_tc2_no_extension_path(hold_family: tuple[dict[str, Any], _Spy], tmp_path: Path) -> None:
    """H10: extension disabled in config, rejected by every entry point, and absent from source."""
    fam, spy = hold_family
    cfg = load_action_branching_config(BRANCH_CFG_PATH)
    assert cfg.allow_mppi_candidate_extension is False
    assert cfg.mppi_candidate_extension_policy == "none_exact_horizon_match"

    # The executed MPPI candidate is exactly the anchor plan's 30-step sequence.
    b = _branch(fam, "mppi_selected_open_loop")
    anchor_plan = spy.last_plan["mppi_selected_open_loop"]
    assert anchor_plan.planning_timestamp_ns == ANCHOR_NS
    sel = np.asarray(anchor_plan.selected_control_sequence, dtype=np.float64)
    assert b["future_10hz"]["proposed_candidate_10hz"].tobytes() == sel.tobytes()
    assert b["extension_policy"] == "none_exact_horizon_match"

    # A 20-step plan cannot be stretched to 30.
    short = dataclasses.replace(anchor_plan, selected_control_sequence=sel[:20].copy())
    with pytest.raises(ContractError, match="exact unified shape"):
        make_mppi_selected_candidate_plan(short, cfg)
    with pytest.raises(ConfigurationError, match="extension is forbidden"):
        make_mppi_selected_candidate_plan(
            anchor_plan, dataclasses.replace(cfg, allow_mppi_candidate_extension=True)
        )
    text = BRANCH_CFG_PATH.read_text(encoding="utf-8")
    bad = tmp_path / "ext.yaml"
    bad.write_text(text.replace("allow_mppi_candidate_extension: false", "allow_mppi_candidate_extension: true"), encoding="utf-8")
    with pytest.raises(ConfigurationError, match="forbidden"):
        load_action_branching_config(bad)

    # No extension implementation remains in the package.
    tokens = ("hold_zero_beyond_mppi_horizon", "hold_last_beyond_mppi_horizon")
    hits = [
        str(p.relative_to(REPO_ROOT))
        for p in (REPO_ROOT / "src" / "narrow_nav").rglob("*.py")
        if any(t in p.read_text(encoding="utf-8") for t in tokens)
    ]
    assert hits == []
    _write_evidence(
        "d12a_06_tc2_no_extension",
        {
            "status": "PASS",
            "allow_mppi_candidate_extension": False,
            "mppi_candidate_extension_policy": cfg.mppi_candidate_extension_policy,
            "executed_candidate_equals_anchor_plan_bytes": True,
            "short_plan_rejected": True,
            "allow_true_rejected_by_loader_and_builder": True,
            "extension_tokens_in_src": hits,
        },
    )
