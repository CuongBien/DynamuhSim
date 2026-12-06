"""D12b-MIX native gate (P2 anchors + P3 branch set) on one logical episode.

``fa_head_on_w120`` (ORCA, H2, seed 90903), profile ``action_branching_v2``:

1. Run the natural closed-loop reference episode and detect interaction events.
2. For every anchor (early, late) run the K = 4 branch set; both anchors share one
   ``branch_family_id`` / ``split_group_id``.
3. Check the records, labels, anchor metadata and alternative selection, and that each branch
   prefix reproduces the reference trajectory at its anchor bit for bit.
4. Replay the reference + detection and the 4a branch, and compare bit for bit.

The logical episode ID resolves to 4b at the early anchor and 4a at the late anchor, so both
alternative kinds run natively. Evidence goes to ``runs/task_d12b_local/evidence/``.
"""

from __future__ import annotations

import json
from time import perf_counter
from typing import Any

import numpy as np
import pytest

import narrow_nav.dataset.action_branching as ab
from narrow_nav.dataset.action_branching import (
    BRANCHING_SCHEMA_VERSION,
    build_action_conditioned_label_record,
    build_branch_set_specs,
    detect_interaction_events,
    load_action_branching_config,
    make_scripted_candidate_plan,
    run_natural_reference_episode,
    validate_branch_family_splits,
)
from narrow_nav.navigation import load_mppi_baseline_config
from tests.simulation.test_action_branching_09_09 import (
    MPPI_CFG_PATH,
    REPO_ROOT,
    _build_branch_sim_cfg,
    _get_case,
)

V2_PATH = REPO_ROOT / "configs" / "dataset" / "action_branching_v2.yaml"
EVIDENCE_DIR = REPO_ROOT / "runs" / "task_d12b_local" / "evidence"
LOGICAL_ID = "fa_head_on_w120_orca_h2_s90903"
SEED = 90903
MPPI_SEED = 100000 + SEED
DT_NS = 50_000_000


def _sim_cfg() -> Any:
    return _build_branch_sim_cfg(
        _get_case("fa_head_on_w120"),
        backend_id="orca",
        episode_seed=SEED,
        reaction_class="H2",
        variant="steady",
        include_depth=False,
    )


def _reference() -> Any:
    return run_natural_reference_episode(
        _sim_cfg(),
        episode_seed=SEED,
        mppi_seed=MPPI_SEED,
        human_backend_id="orca",
        mppi_cfg=load_mppi_baseline_config(MPPI_CFG_PATH),
        include_depth=False,
    )


def _family(cfg: Any, anchor: Any, specs: list[Any], wall: dict[str, float]) -> dict[str, Any]:
    real_single = ab._execute_single_branch_from_reset

    def timed(*args: Any, candidate_spec: Any, **kwargs: Any) -> dict[str, Any]:
        t0 = perf_counter()
        try:
            return real_single(*args, candidate_spec=candidate_spec, **kwargs)
        finally:
            wall[f"{anchor.anchor_role}:{candidate_spec.branch_name}"] = perf_counter() - t0

    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(ab, "_execute_single_branch_from_reset", timed)
        return ab.execute_branch_family(
            _sim_cfg(),
            branch_family_id=f"{LOGICAL_ID}_{anchor.interaction_event_id}",
            split="train",
            episode_seed=SEED,
            mppi_seed=MPPI_SEED,
            anchor_time_ns=anchor.anchor_time_ns,
            human_backend_id="orca",
            mppi_cfg=load_mppi_baseline_config(MPPI_CFG_PATH),
            branch_cfg=cfg,
            branch_specs=specs,
            include_depth=False,
            anchor_context=anchor,
        )


@pytest.fixture(scope="module")
def run() -> dict[str, Any]:
    cfg = load_action_branching_config(V2_PATH)
    t0 = perf_counter()
    ref = _reference()
    ref_s = perf_counter() - t0
    det = detect_interaction_events(
        ref,
        cfg.anchor_policy,
        min_prefix_history_ns=cfg.min_prefix_history_ns,
        grid_dt_ns=cfg.dataset_grid_dt_ns,
    )
    wall: dict[str, float] = {}
    families = []
    for event in det["events"]:
        for anchor in event.anchor_contexts(LOGICAL_ID, cfg.anchor_policy):
            specs, selection = build_branch_set_specs(
                cfg,
                logical_episode_id=LOGICAL_ID,
                interaction_event_id=anchor.interaction_event_id,
                anchor_role=anchor.anchor_role,
            )
            families.append((anchor, selection, _family(cfg, anchor, specs, wall)))
    return {"cfg": cfg, "ref": ref, "ref_s": ref_s, "det": det, "families": families, "wall": wall}


def test_d12b_p2_detects_early_and_late_anchor(run: dict[str, Any]) -> None:
    det, ref, cfg = run["det"], run["ref"], run["cfg"]
    assert len(det["events"]) == 1
    (event,) = det["events"]
    assert event.interaction_event_id == "event_000"
    assert event.member_entity_ids == ("human_01",)
    onset = event.member_onsets[0]
    grid = cfg.dataset_grid_dt_ns
    on_grid = ref.time_ns % grid == 0
    t = ref.time_ns[on_grid]
    d = np.hypot(*(ref.human_xy[on_grid, 0] - ref.robot_xy[on_grid]).T)
    trig = np.zeros(t.size, dtype=bool)
    trig[1:] = (d[1:] <= 3.0) & (d[1:] < d[:-1])  # approaching: d(t) < d(t - 100 ms)
    first = int(np.flatnonzero(trig)[0])
    assert onset["crossing_time_ns"] == int(t[first])
    assert onset["crossing_distance_m"] == float(d[first])
    if t[first] >= cfg.min_prefix_history_ns:
        assert onset["trigger_rule"] == "threshold_crossing"
        assert event.early_anchor_time_ns == int(t[first])
    else:
        assert onset["trigger_rule"] == "already_within_at_min_history"
        assert event.early_anchor_time_ns == cfg.min_prefix_history_ns
    assert event.early_anchor_time_ns % grid == 0
    assert event.early_anchor_time_ns >= cfg.min_prefix_history_ns
    assert event.late_anchor_time_ns == event.early_anchor_time_ns + 1_000_000_000
    assert event.late_anchor_time_ns < ref.terminal_time_ns


def test_d12b_p3_each_anchor_runs_k4_in_one_family(run: dict[str, Any]) -> None:
    families = run["families"]
    assert [a.anchor_role for a, _, _ in families] == ["early", "late"]
    fam_ids = {f["branch_family_id"] for _, _, f in families}
    assert len(fam_ids) == 1
    validate_branch_family_splits([f for _, _, f in families])
    kinds = []
    for anchor, selection, fam in families:
        branches = fam["branches"]
        assert len(branches) == 4
        assert fam["anchor_context"] == anchor.to_dict()
        names = [b["branch_name"] for b in branches]
        assert names[:3] == ["natural_closed_loop_mppi", "scripted_advance", "scripted_stop"]
        assert len({b["episode_id"] for b in branches}) == 4
        for b in branches:
            assert b["schema_version"] == BRANCHING_SCHEMA_VERSION == 3
            assert b["split_group_id"] == b["branch_family_id"]
            assert b["anchor_role"] == anchor.anchor_role
            assert b["interaction_event_id"] == "event_000"
            assert b["early_anchor_time_ns"] == anchor.early_anchor_time_ns
            assert b["anchor_time_ns"] == anchor.anchor_time_ns
            assert anchor.anchor_role in b["episode_id"]
            label = build_action_conditioned_label_record(b)
            assert label["anchor_role"] == anchor.anchor_role
            assert label["candidate_source_kind"] == b["candidate_source_kind"]
            assert label["unexecuted_candidate_human_labels_generated"] is False
        assert [b["candidate_source_kind"] for b in branches[:3]] == [
            "mppi_closed_loop",
            "scripted",
            "scripted",
        ]
        assert all(b["alternative_kind"] is None for b in branches[:3])
        alt = branches[3]
        assert alt["alternative_kind"] == selection.alternative_kind
        meta = alt["alternative_selection"]
        assert meta["selection_hash_sha256"] == selection.selection_hash_sha256
        assert meta["anchor_role"] == anchor.anchor_role
        assert alt["known_before_anchor"] is True
        assert alt["safety_shield_active"] is True
        assert alt["stress_test_safety_disabled"] is False
        if selection.alternative_kind == "4a":
            assert alt["branch_name"] == "mppi_sampled_candidate"
            assert alt["candidate_source_kind"] == "mppi_sampled"
            assert meta["candidate_index"] >= 8
            assert alt["source_anchor_plan_id"] is not None
            assert alt["executed_candidate_count"] == 1
            assert alt["unexecuted_mppi_candidates_excluded_from_labels"] == alt["anchor_mppi_num_samples"] - 1
        else:
            assert alt["candidate_source_kind"] == "scripted"
            assert alt["branch_name"] == selection.scripted_profile
            ref_plan = make_scripted_candidate_plan(selection.scripted_profile, run["cfg"])
            np.testing.assert_array_equal(
                alt["future_10hz"]["proposed_candidate_10hz"], ref_plan.proposed_10hz_controls
            )
        kinds.append(selection.alternative_kind)
    assert kinds == ["4b", "4a"]


def test_d12b_branch_prefix_reproduces_reference(run: dict[str, Any]) -> None:
    ref = run["ref"]
    for anchor, _, fam in run["families"]:
        i = int(np.flatnonzero(ref.time_ns == anchor.anchor_time_ns)[0])
        for b in fam["branches"]:
            pose = np.asarray(b["future_10hz"]["anchor_robot_pose_world"], dtype=np.float64)
            assert pose[:2].tobytes() == ref.robot_xy[i].tobytes(), b["branch_name"]
            humans = np.asarray(b["future_10hz"]["anchor_human_states_world"], dtype=np.float64)
            assert humans[0, :2].tobytes() == ref.human_xy[i, 0].tobytes(), b["branch_name"]


def test_d12b_replay_is_bit_exact(run: dict[str, Any]) -> None:
    cfg = run["cfg"]
    ref2 = _reference()
    ref = run["ref"]
    for f in ("time_ns", "robot_xy", "human_xy"):
        assert getattr(ref, f).tobytes() == getattr(ref2, f).tobytes(), f
    det2 = detect_interaction_events(
        ref2,
        cfg.anchor_policy,
        min_prefix_history_ns=cfg.min_prefix_history_ns,
        grid_dt_ns=cfg.dataset_grid_dt_ns,
    )
    assert [e.to_dict() for e in det2["events"]] == [e.to_dict() for e in run["det"]["events"]]

    anchor, _, fam = next(x for x in run["families"] if x[1].alternative_kind == "4a")
    specs, _ = build_branch_set_specs(
        cfg,
        logical_episode_id=LOGICAL_ID,
        interaction_event_id=anchor.interaction_event_id,
        anchor_role=anchor.anchor_role,
    )
    again = _family(cfg, anchor, [specs[3]], {})["branches"][0]
    first = fam["branches"][3]
    assert again["alternative_selection"] == first["alternative_selection"]
    assert again["candidate_id"] == first["candidate_id"]
    assert again["prefix_fingerprint"] == first["prefix_fingerprint"]
    for group in ("future_10hz", "post_native_50ms"):
        for key, val in first[group].items():
            if isinstance(val, np.ndarray):
                assert val.tobytes() == np.asarray(again[group][key]).tobytes(), f"{group}.{key}"
            elif key != "m1_human_trajectory_target":
                assert val == again[group][key], f"{group}.{key}"
        m1a, m1b = first[group].get("m1_human_trajectory_target"), again[group].get(
            "m1_human_trajectory_target"
        )
        if m1a is not None:
            for k in ("values", "mask"):
                assert np.asarray(m1a[k]).tobytes() == np.asarray(m1b[k]).tobytes()

    _write_evidence(run)


def _write_evidence(run: dict[str, Any]) -> None:
    ref, det = run["ref"], run["det"]
    rows = []
    for anchor, selection, fam in run["families"]:
        for b in fam["branches"]:
            f10 = b["future_10hz"]
            rows.append(
                {
                    "anchor_role": anchor.anchor_role,
                    "anchor_time_ns": anchor.anchor_time_ns,
                    "branch_name": b["branch_name"],
                    "candidate_source_kind": b["candidate_source_kind"],
                    "alternative_kind": b["alternative_kind"],
                    "valid_steps": int(np.sum(f10["valid_horizon_mask"])),
                    "shield_steps": int(np.sum(f10["safety_intervened_10hz_mask"])),
                    "matched_steps": int(np.sum(f10["applied_matches_candidate_mask"])),
                    "wall_time_s": round(run["wall"][f"{anchor.anchor_role}:{b['branch_name']}"], 3),
                }
            )
    alt = {
        a.anchor_role: fam["branches"][3]["alternative_selection"] for a, _, fam in run["families"]
    }
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    (EVIDENCE_DIR / "d12b_anchors_branch_set_native.json").write_text(
        json.dumps(
            {
                "status": "PASS",
                "profile": "action_branching_v2",
                "case": "fa_head_on_w120",
                "human_backend": "orca",
                "reaction_class": "H2",
                "episode_seed": SEED,
                "mppi_seed": MPPI_SEED,
                "include_depth": False,
                "logical_episode_id": LOGICAL_ID,
                "reference": {
                    "ticks": int(ref.time_ns.size),
                    "terminal_time_ns": ref.terminal_time_ns,
                    "end_reason": ref.end_reason,
                    "status": ref.status,
                    "wall_time_s": round(run["ref_s"], 3),
                },
                "events": [e.to_dict() for e in det["events"]],
                "per_human": det["per_human"],
                "branch_family_id": run["families"][0][2]["branch_family_id"],
                "alternative_selection": alt,
                "branches": rows,
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
