"""D11-STORAGE: split-dependent trace profile, anchor ticks in full, top-K + random, K rule."""

from __future__ import annotations

import json
from collections import Counter
from dataclasses import replace
from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.dataset.action_branching import (
    _hash_canonical,
    select_mppi_sampled_candidate_index,
)
from narrow_nav.dataset.trace_storage_policy import (
    check_profile_matches_policy,
    load_trace_storage_policy,
    select_trace_profile,
    train_audit_bucket,
    verify_mppi_sampled_provenance,
)
from narrow_nav.navigation import (
    MPPITraceReader,
    MPPITraceRecorder,
    load_mppi_baseline_config,
    load_mppi_trace_profile,
)
from narrow_nav.navigation.trace import (
    MPPITraceStorageProfile,
    topk_weight_mass_rule,
    trace_weight_rows,
)
from tests.unit.test_mppi_deadline_mode import _bundle, _plan

ROOT = Path(__file__).resolve().parents[2]
TRACE_CFG = ROOT / "configs/navigation/mppi_trace_v1.yaml"
POLICY_CFG = ROOT / "configs/dataset/d11_trace_storage_v1.yaml"
MPPI_CFG = ROOT / "configs/navigation/mppi_baseline_v1.yaml"
# TASK 09.13 froze K once from the pilot train traces (D11-STORAGE addendum 2026-12-06).
FROZEN_K = 48
FROZEN_K_EVIDENCE = "docs/reports/dataset/evidence/d11_freeze_k_task_09_13.json"


def _pre_freeze_trace_config(tmp_path: Path) -> Path:
    """The trace config as it stood before the pilot froze K (K and evidence null, policy v1)."""
    text = TRACE_CFG.read_text()
    for frozen, pending in (
        (f"    candidate_retention_k: {FROZEN_K}\n", "    candidate_retention_k: null\n"),
        (f"    candidate_retention_k_evidence: {FROZEN_K_EVIDENCE}\n", "    candidate_retention_k_evidence: null\n"),
        ("top_k_lowest_cost_plus_uniform_random_v2", "top_k_lowest_cost_plus_uniform_random_v1"),
    ):
        assert text.count(frozen) == 1
        text = text.replace(frozen, pending)
    path = tmp_path / "mppi_trace_v1_pre_freeze.yaml"
    path.write_text(text)
    return path
K, M = 8, 6


@pytest.fixture(scope="module")
def policy():
    return load_trace_storage_policy(POLICY_CFG)


@pytest.fixture(scope="module")
def mppi_cfg():
    return load_mppi_baseline_config(MPPI_CFG)


@pytest.fixture(scope="module")
def base_plan(mppi_cfg):
    plan = _plan(mppi_cfg, _bundle())
    assert plan.optimizer_executed
    return plan


def _compact(k=K, m=M):
    return MPPITraceStorageProfile(
        profile_name="compact_train_topk_random",
        tensor_dtype="float32",
        retain_sampled_trajectories=False,
        retain_iteration_traces=False,
        candidate_retention_mode="top_k_by_cost_plus_random",
        candidate_retention_k=k,
        candidate_retention_random_m=m,
        sampling_policy_version="top_k_lowest_cost_plus_uniform_random_v1",
    )


def _plans(base, n):
    return [replace(base, plan_id=f"ep_d11:plan:{i:06d}") for i in range(n)]


def _record(mppi_cfg, profile, plans, out, anchor_ticks=()):
    rec = MPPITraceRecorder(
        episode_id="ep_d11",
        mppi_config=mppi_cfg,
        storage_profile=profile,
        full_retention_ticks=anchor_ticks,
    )
    for tick, plan in enumerate(plans):
        rec.record_plan(plan, tick=tick)
    return MPPITraceReader(rec.publish(out))


# --- writer profile selection -------------------------------------------------------------


def test_d01_evaluation_splits_keep_the_full_trace(policy):
    for split in ("val_id", "test_id", "test_ood", "validation", "test"):
        out = select_trace_profile({"split": split, "branch_family_id": "f" * 64}, policy, phase="production")
        assert out == {"profile": "pilot_full_p23", "reason": "evaluation_split", "split": split}
    with pytest.raises(ContractError, match="no trace storage rule"):
        select_trace_profile({"split": "holdout", "branch_family_id": "f"}, policy, phase="production")


def test_d02_train_audit_is_a_hash_of_family_id(policy):
    ids = [f"{i:064x}" for i in range(4000)]
    picks = [select_trace_profile({"split": "train", "branch_family_id": f}, policy, phase="production") for f in ids]
    audit = [p for p in picks if p["reason"] == "train_audit_sample"]
    assert {p["profile"] for p in audit} == {"pilot_full_p23"}
    assert {p["profile"] for p in picks if p not in audit} == {"compact_train_topk_random"}
    assert abs(len(audit) / len(ids) - 0.05) < 0.012
    # Same answer on every call and for every member of a family; matches the documented formula.
    for f, pick in zip(ids[:200], picks[:200], strict=True):
        assert pick == select_trace_profile({"split": "train", "branch_family_id": f}, policy, phase="production")
        assert (pick["reason"] == "train_audit_sample") == (
            int(sha256(f.encode()).hexdigest(), 16) % 20 == 0
        )
    assert train_audit_bucket("abc", 20) == int(
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", 16
    ) % 20


def test_d03_train_audit_on_the_d18_plan(policy):
    from narrow_nav.dataset.master_plan import StratifiedMasterPlan
    from narrow_nav.dataset.splits import load_split_qa_config
    from tests.dataset.test_d18_splits_unit import fixture_catalog

    catalog = fixture_catalog()
    plan = StratifiedMasterPlan(catalog, load_split_qa_config(ROOT / "configs/dataset/d18_splits_qa_v1.yaml"))
    counts = Counter()
    for i in range(len(plan.allocation.families)):
        record = plan.record(2 * i + 1)
        counts[(record["split"], select_trace_profile(record, policy, phase="production")["reason"])] += 1
    train = counts[("train", "train_audit_sample")] + counts[("train", "train_compact")]
    assert train == 10_000
    assert 400 <= counts[("train", "train_audit_sample")] <= 600
    assert counts[("val_id", "evaluation_split")] == 500
    assert counts[("test_ood", "evaluation_split")] == 1000


def test_d04_writer_guard_and_policy_validation(policy, tmp_path):
    full, _ = load_mppi_trace_profile(TRACE_CFG, "pilot_full_p23")
    eval_record = {"split": "test_id", "branch_family_id": "x"}
    check_profile_matches_policy(eval_record, full, policy, phase="production")
    with pytest.raises(ContractError, match="must use trace profile 'pilot_full_p23'"):
        check_profile_matches_policy(eval_record, _compact(), policy, phase="production")
    bad = POLICY_CFG.read_text().replace("anchor_tick_full_retention: true", "anchor_tick_full_retention: false")
    path = tmp_path / "bad.yaml"
    path.write_text(bad)
    with pytest.raises(ConfigurationError, match="anchor ticks"):
        load_trace_storage_policy(path)


def test_d05_compact_profile_refuses_to_load_until_k_and_m_are_set(tmp_path):
    with pytest.raises(ConfigurationError, match="measured on the pilot"):
        load_mppi_trace_profile(_pre_freeze_trace_config(tmp_path), "compact_train_topk_random")
    frozen, _ = load_mppi_trace_profile(TRACE_CFG, "compact_train_topk_random")
    assert (frozen.candidate_retention_k, frozen.candidate_retention_random_m) == (FROZEN_K, 16)
    with pytest.raises(ConfigurationError, match="candidate_retention_random_m is required"):
        replace(_compact(), candidate_retention_random_m=None)
    with pytest.raises(ConfigurationError, match="only applies"):
        MPPITraceStorageProfile(
            profile_name="x", candidate_retention_mode="top_k_by_cost",
            candidate_retention_k=4, candidate_retention_random_m=2,
        )
    # The provisional 09.08 profile is unchanged.
    old, _ = load_mppi_trace_profile(TRACE_CFG, "compact_training_candidate_provisional")
    assert (old.candidate_retention_mode, old.candidate_retention_k) == ("top_k_by_cost", 16)


# --- top-K + random retention ---------------------------------------------------------------


def test_d06_top_k_then_uniform_random_with_original_indices(mppi_cfg, base_plan, tmp_path):
    plans = _plans(base_plan, 3)
    reader = _record(mppi_cfg, _compact(), plans, tmp_path / "compact")
    assert reader.verify_integrity()["verified"] is True
    idx = reader.tensors["candidate_indices"]
    assert idx.shape == (3, K + M)
    order = np.argsort(base_plan.candidate_costs, kind="stable")
    top = set(order[:K].tolist())
    for row in range(3):
        rec = reader.plans[row]
        assert rec["num_top_k_retained"] == K and rec["num_samples_retained"] == K + M
        assert idx[row, :K].tolist() == order[:K].tolist()
        extra = idx[row, K:].tolist()
        assert extra == sorted(extra) and not set(extra) & top and len(set(extra)) == M
        # Every retained tensor row is the original candidate at its stored index.
        assert np.array_equal(
            reader.tensors["sampled_controls"][row],
            base_plan.sampled_controls[idx[row]].astype(np.float32),
        )
        assert np.array_equal(
            reader.tensors["candidate_costs"][row],
            base_plan.candidate_costs[idx[row]].astype(np.float64),
        )
    # The random part depends on the plan ID only: different per plan, same on replay.
    assert len({tuple(idx[r, K:]) for r in range(3)}) > 1
    again = _record(mppi_cfg, _compact(), plans, tmp_path / "compact_again")
    assert np.array_equal(again.tensors["candidate_indices"], idx)
    # Random candidates include costs worse than the whole top-K.
    worst_top = float(np.max(base_plan.candidate_costs[order[:K]]))
    assert any(float(base_plan.candidate_costs[i]) > worst_top for i in idx[:, K:].ravel())


def test_d07_random_draw_is_uniform_outside_top_k(base_plan):
    from narrow_nav.navigation.trace import _select_candidate_indices

    profile = _compact()
    hits = Counter()
    for i in range(3000):
        idx, k = _select_candidate_indices(replace(base_plan, plan_id=f"u:{i}"), profile)
        assert k == K
        hits.update(idx[K:].tolist())
    pool = base_plan.sampled_controls.shape[0] - K
    expected = 3000 * M / pool
    assert len(hits) == pool
    assert max(abs(v - expected) for v in hits.values()) < 0.45 * expected


# --- anchor tick kept in full ---------------------------------------------------------------


@pytest.mark.parametrize("profile_kind", ["compact", "full"])
def test_d08_anchor_tick_kept_in_full_in_every_profile(mppi_cfg, base_plan, tmp_path, profile_kind):
    profile = _compact() if profile_kind == "compact" else load_mppi_trace_profile(TRACE_CFG, "pilot_full_p23")[0]
    plans = _plans(base_plan, 5)
    reader = _record(mppi_cfg, profile, plans, tmp_path / profile_kind, anchor_ticks=(3,))
    report = reader.verify_integrity()
    assert report["verified"] is True
    assert [r["full_retention_anchor"] for r in reader.plans] == [False, False, False, True, False]
    anchor = reader.anchor_plan(3)
    b = base_plan.sampled_controls.shape[0]
    assert anchor["sampled_controls"].shape == (b, 30, 3)
    for key in ("sampled_controls", "sampled_trajectories", "candidate_costs", "cost_components",
                "candidate_weights", "action_feasibility_mask", "optimized_controls"):
        native = np.asarray(getattr(base_plan, key))
        assert anchor[key].dtype == native.dtype
        assert anchor[key].tobytes() == native.tobytes(), key
    manifest = reader.manifest["anchor_full_retention"]
    assert manifest["declared_ticks"] == [3] and manifest["rows"][0]["row_index"] == 3
    with pytest.raises(ContractError, match="no unique full-retention anchor"):
        reader.anchor_plan(2)


def test_d09_anchor_tamper_is_detected(mppi_cfg, base_plan, tmp_path):
    _record(mppi_cfg, _compact(), _plans(base_plan, 2), tmp_path / "t", anchor_ticks=(1,))
    out = tmp_path / "t"
    manifest = json.loads((out / "manifest.json").read_text())
    manifest["anchor_full_retention"]["rows"][0]["anchor_sampled_controls_sha256"] = "0" * 64
    (out / "manifest.json").write_text(json.dumps(manifest))
    with pytest.raises(ContractError, match="anchor tensor 'anchor_sampled_controls' hash mismatch"):
        MPPITraceReader(out).verify_integrity()


def test_d10_4a_provenance_rechecked_from_compact_trace(mppi_cfg, base_plan, tmp_path):
    """The 4a index is outside the top-K, yet the anchor kept in full lets it be rechecked."""
    reader = _record(mppi_cfg, _compact(k=4, m=2), _plans(base_plan, 3), tmp_path / "nat", anchor_ticks=(2,))
    anchor_plan = _plans(base_plan, 3)[2]
    seed = 123_457
    pick = select_mppi_sampled_candidate_index(
        np.asarray(anchor_plan.action_feasibility_mask), seed=seed,
        include_structured_candidates=mppi_cfg.include_structured_candidates,
    )
    idx = pick["candidate_index"]
    assert idx not in set(reader.tensors["candidate_indices"][2].tolist())
    mppi_fp = {
        "optimized_controls_sha256": sha256(
            np.ascontiguousarray(anchor_plan.optimized_controls).tobytes()).hexdigest(),
        "sampled_controls_sha256": sha256(
            np.ascontiguousarray(anchor_plan.sampled_controls).tobytes()).hexdigest(),
        "candidate_costs_sha256": sha256(
            np.ascontiguousarray(anchor_plan.candidate_costs).tobytes()).hexdigest(),
        "cmd_filtered": [anchor_plan.cmd_filtered.linear_x, anchor_plan.cmd_filtered.linear_y,
                         anchor_plan.cmd_filtered.angular_z],
    }
    branch = {
        "candidate_source_kind": "mppi_sampled",
        "anchor_time_ns": 2 * 50_000_000,
        "prefix_fingerprint": {"mppi_controller_sha256": _hash_canonical(mppi_fp)},
        "alternative_selection": {"candidate_sampling_seed": seed, "candidate_index": idx},
        "future_10hz": {"proposed_candidate_10hz": anchor_plan.sampled_controls[idx].copy()},
    }
    kwargs = {"control_dt_ns": 50_000_000,
              "include_structured_candidates": mppi_cfg.include_structured_candidates}
    out = verify_mppi_sampled_provenance(branch, reader, **kwargs)
    assert out["verified"] is True and out["candidate_index"] == idx
    wrong_index = {**branch, "alternative_selection": {"candidate_sampling_seed": seed, "candidate_index": idx + 1}}
    with pytest.raises(ContractError, match="replayed 4a draw"):
        verify_mppi_sampled_provenance(wrong_index, reader, **kwargs)
    wrong_fp = {**branch, "prefix_fingerprint": {"mppi_controller_sha256": "0" * 64}}
    with pytest.raises(ContractError, match="prefix fingerprint"):
        verify_mppi_sampled_provenance(wrong_fp, reader, **kwargs)
    controls = branch["future_10hz"]["proposed_candidate_10hz"].copy()
    controls[0, 0] += 1e-9
    with pytest.raises(ContractError, match="differ from the anchor sample"):
        verify_mppi_sampled_provenance({**branch, "future_10hz": {"proposed_candidate_10hz": controls}},
                                       reader, **kwargs)


# --- K rule ---------------------------------------------------------------------------------


def test_d11_k_rule_on_constructed_weights():
    def row(top_mass, k_top, b=128):
        w = np.full(b, (1.0 - top_mass) / (b - k_top))
        w[:k_top] = top_mass / k_top
        return w

    # 95 ticks reach 99 % with 4 candidates, 5 ticks need 50: K = 4 at 95 %, 50 at 96 %.
    rows = [row(0.995, 4)] * 95 + [row(0.995, 50)] * 5
    out = topk_weight_mass_rule(rows, mass_min=0.99, tick_fraction_min=0.95)
    assert out["k"] == 4 and out["fraction_of_ticks_meeting_mass_at_k"] == 0.95
    assert topk_weight_mass_rule(rows, mass_min=0.99, tick_fraction_min=0.96)["k"] == 50
    uniform = [np.full(128, 1 / 128)] * 10
    assert topk_weight_mass_rule(uniform, mass_min=0.99, tick_fraction_min=0.95)["k"] == 127
    one_hot = np.zeros(128)
    one_hot[7] = 1.0
    assert topk_weight_mass_rule([one_hot], mass_min=0.99, tick_fraction_min=0.95)["k"] == 1
    with pytest.raises(ContractError, match="not normalised"):
        topk_weight_mass_rule([np.full(128, 0.5)], mass_min=0.99, tick_fraction_min=0.95)
    with pytest.raises(ContractError, match="no optimizer-executed"):
        topk_weight_mass_rule([], mass_min=0.99, tick_fraction_min=0.95)


def test_d12_k_rule_reads_full_traces_only(mppi_cfg, base_plan, tmp_path):
    full, _ = load_mppi_trace_profile(TRACE_CFG, "pilot_full_p23")
    reader = _record(mppi_cfg, full, _plans(base_plan, 4), tmp_path / "full")
    rows = trace_weight_rows(reader)
    assert len(rows) == 4
    out = topk_weight_mass_rule(rows, mass_min=0.99, tick_fraction_min=0.95)
    w = np.sort(base_plan.candidate_weights.astype(np.float32).astype(np.float64))[::-1]
    expected = int(np.searchsorted(np.cumsum(w) / w.sum(), 0.99 - 1e-12)) + 1
    assert out["k"] == expected
    compact = _record(mppi_cfg, _compact(), _plans(base_plan, 2), tmp_path / "c")
    with pytest.raises(ContractError, match="keep every candidate"):
        trace_weight_rows(compact)


# --- D11-STORAGE addendum 2026-12-06 --------------------------------------------------------


def test_d12_pilot_phase_keeps_every_split_full(policy):
    for split in ("train", "val_id", "test_id", "test_ood"):
        for family in ("a", "b" * 64):
            out = select_trace_profile({"split": split, "branch_family_id": family}, policy, phase="pilot")
            assert (out["profile"], out["reason"]) == ("pilot_full_p23", "pilot_all_full")
    with pytest.raises(ContractError, match="phase"):
        select_trace_profile({"split": "train", "branch_family_id": "a"}, policy, phase="release")


def test_d13_policy_refuses_unapproved_or_deprecated_profiles(tmp_path):
    for old, new, match in (
        ("compact_profile: compact_train_topk_random", "compact_profile: compact_training_candidate_provisional", "approved"),
        ("  pilot: all_full", "  pilot: by_split", "phases"),
    ):
        path = tmp_path / "policy.yaml"
        text = POLICY_CFG.read_text().replace(old, new)
        text = text.replace("trace_config: configs/", f"trace_config: {ROOT}/configs/")
        path.write_text(text)
        with pytest.raises(ConfigurationError, match=match):
            load_trace_storage_policy(path)


def test_d14_m_is_16_and_k_formula():
    from omegaconf import OmegaConf

    from narrow_nav.navigation.trace import freeze_compact_k

    profiles = OmegaConf.to_container(OmegaConf.load(TRACE_CFG), resolve=True)["profiles"]
    compact = profiles["compact_train_topk_random"]
    assert compact["candidate_retention_random_m"] == 16
    assert compact["candidate_retention_k"] == FROZEN_K
    assert compact["candidate_retention_k_evidence"] == FROZEN_K_EVIDENCE
    assert (ROOT / FROZEN_K_EVIDENCE).is_file()
    assert json.loads((ROOT / FROZEN_K_EVIDENCE).read_text())["k_frozen"] == FROZEN_K
    assert compact["sampling_policy_version"] == "top_k_lowest_cost_plus_uniform_random_v2"
    assert compact["researcher_approved_for_production"] is True
    assert profiles["pilot_full_p23"]["researcher_approved_for_production"] is True
    provisional = profiles["compact_training_candidate_provisional"]
    assert provisional["deprecated"] is True and provisional["researcher_approved_for_production"] is False
    b = load_mppi_baseline_config(MPPI_CFG).num_samples  # B from the MPPI config
    assert [freeze_compact_k(k, batch_size=b, random_m=16) for k in (1, 8, 9, 13, 100, 112, 113)] == [
        8, 8, 16, 16, 104, 112, 112
    ]
    assert freeze_compact_k(30, batch_size=64, random_m=16) == 32
    assert freeze_compact_k(47, batch_size=64, random_m=16) == 48
    with pytest.raises(ConfigurationError):
        freeze_compact_k(4, batch_size=16, random_m=16)


def test_d15_costs_are_float64_in_every_profile(mppi_cfg, base_plan, tmp_path):
    for name, profile in (
        ("full", load_mppi_trace_profile(TRACE_CFG, "pilot_full_p23")[0]),
        ("compact", _compact()),
    ):
        reader = _record(mppi_cfg, profile, _plans(base_plan, 3), tmp_path / name, anchor_ticks=(1,))
        report = reader.verify_integrity()
        assert report["trace_schema_version"] == 2 and report["warnings"] == []
        assert reader.manifest["schema_version"] == 2
        assert reader.tensors["candidate_costs"].dtype == np.float64
        assert reader.tensors["anchor_candidate_costs"].dtype == np.float64
        assert reader.tensors["sampled_controls"].dtype == np.float32  # others keep float32
        if name == "full":
            assert report["max_weight_recomp_err"] < 1e-6


def _rewrite(trace_dir, *, schema, costs_dtype, weight_nudge=0.0):
    npz_path = trace_dir / "mppi_tensors.npz"
    with np.load(npz_path) as npz:
        arrays = {k: npz[k].copy() for k in npz.files}
    arrays["candidate_costs"] = arrays["candidate_costs"].astype(costs_dtype)
    if weight_nudge:
        w = arrays["candidate_weights"]
        top = np.argsort(-w[0])[:2]
        w[0, top[0]] += weight_nudge
        w[0, top[1]] -= weight_nudge
    np.savez_compressed(npz_path, **arrays)
    manifest = json.loads((trace_dir / "manifest.json").read_text())
    manifest["schema_version"] = schema
    manifest["files"]["mppi_tensors.npz"]["sha256"] = sha256(npz_path.read_bytes()).hexdigest()
    (trace_dir / "manifest.json").write_text(json.dumps(manifest))
    return MPPITraceReader(trace_dir)


def test_d16_legacy_float32_costs_downgrade_only_the_softmax_check(mppi_cfg, base_plan, tmp_path):
    full = load_mppi_trace_profile(TRACE_CFG, "pilot_full_p23")[0]
    _record(mppi_cfg, full, _plans(base_plan, 2), tmp_path / "legacy")
    legacy = _rewrite(tmp_path / "legacy", schema=1, costs_dtype=np.float32, weight_nudge=5e-4)
    report = legacy.verify_integrity()
    assert report["warnings"] == ["legacy_float32_costs"] and report["max_weight_recomp_err"] > 1e-4
    # The same mismatch on a schema-2 trace with float64 costs is an error.
    _record(mppi_cfg, full, _plans(base_plan, 2), tmp_path / "v2")
    current = _rewrite(tmp_path / "v2", schema=2, costs_dtype=np.float64, weight_nudge=5e-4)
    with pytest.raises(ContractError, match="softmax weight mismatch"):
        current.verify_integrity()
    _record(mppi_cfg, full, _plans(base_plan, 2), tmp_path / "v2f32")
    with pytest.raises(ContractError, match="must be float64"):
        _rewrite(tmp_path / "v2f32", schema=2, costs_dtype=np.float32).verify_integrity()


def _audit_and_compact_families():
    audit = next(f"fam{i}" for i in range(1000) if train_audit_bucket(f"fam{i}", 20) == 0)
    compact = next(f"fam{i}" for i in range(1000) if train_audit_bucket(f"fam{i}", 20) != 0)
    return audit, compact


def test_d17_pilot_and_production_gates(mppi_cfg, base_plan, policy, tmp_path):
    from narrow_nav.dataset.trace_storage_policy import (
        pilot_storage_gate,
        production_shard_gate,
    )

    full = load_mppi_trace_profile(TRACE_CFG, "pilot_full_p23")[0]
    audit, compact_family = _audit_and_compact_families()
    full_trace = _record(mppi_cfg, full, _plans(base_plan, 2), tmp_path / "full")
    compact_trace = _record(mppi_cfg, _compact(), _plans(base_plan, 2), tmp_path / "compact")
    records = [
        {"split": "train", "branch_family_id": audit},
        {"split": "train", "branch_family_id": compact_family},
        {"split": "test_ood", "branch_family_id": "ood"},
    ]
    report = pilot_storage_gate(
        pilot_traces=[(r, full_trace) for r in records],
        sampled_branches=[],
        plan_records=records + records[:1],
        policy=policy,
        control_dt_ns=mppi_cfg_control_dt(mppi_cfg),
        include_structured_candidates=mppi_cfg.include_structured_candidates,
    )
    assert report["traces_verified"] == 3 and report["plan_families"] == 3
    assert report["production_dry_run_records_by_reason"] == {
        "train_audit_sample": 2, "train_compact": 1, "evaluation_split": 1
    }
    with pytest.raises(ContractError, match="pilot storage gate failed"):
        pilot_storage_gate(
            pilot_traces=[(records[1], compact_trace)], sampled_branches=[], plan_records=records,
            policy=policy, control_dt_ns=mppi_cfg_control_dt(mppi_cfg),
            include_structured_candidates=mppi_cfg.include_structured_candidates,
        )
    shard = [(records[0], full_trace), (records[1], compact_trace), (records[2], full_trace)]
    assert production_shard_gate(shard=shard, policy=policy)["train_audit_full"] == 1
    with pytest.raises(ContractError, match="production shard gate failed"):
        production_shard_gate(shard=[(records[0], compact_trace)], policy=policy)
    with pytest.raises(ContractError, match="production shard gate failed"):
        production_shard_gate(shard=[(records[1], full_trace)], policy=policy)


def mppi_cfg_control_dt(cfg):
    return round(cfg.control_dt_s * 1e9)


def test_d18_freeze_k_writes_once(mppi_cfg, base_plan, tmp_path, monkeypatch):
    import importlib.util

    spec = importlib.util.spec_from_file_location("d11k", ROOT / "scripts/diagnostics/d11_topk_weight_mass.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    full = load_mppi_trace_profile(TRACE_CFG, "pilot_full_p23")[0]
    train = _record(mppi_cfg, full, _plans(base_plan, 4), tmp_path / "train")
    _record(mppi_cfg, full, _plans(base_plan, 1), tmp_path / "val")  # val_id: never measured
    index = tmp_path / "index.jsonl"
    index.write_text(
        json.dumps({"trace_dir": str(tmp_path / "train"), "split": "train", "backend": "orca", "scenario_card_id": "FA"})
        + "\n"
        + json.dumps({"trace_dir": str(tmp_path / "val"), "split": "val_id", "backend": "orca", "scenario_card_id": "FA"})
        + "\n"
    )
    config = tmp_path / "mppi_trace_v1.yaml"
    config.write_text(_pre_freeze_trace_config(tmp_path).read_text())
    out = tmp_path / "freeze.json"
    assert module.main(["--freeze-k", "--trace-index", str(index), "--trace-config", str(config), "--out", str(out)]) == 0
    evidence = json.loads(out.read_text())
    assert evidence["train_traces"] == 1 and evidence["excluded_non_train_traces"] == 1
    k = evidence["k_frozen"]
    assert k % 8 == 0 and k <= 128 - 16
    rows = trace_weight_rows(train)
    assert evidence["rule"]["k"] == topk_weight_mass_rule(rows, mass_min=0.99, tick_fraction_min=0.95)["k"]
    profile, _ = load_mppi_trace_profile(config, "compact_train_topk_random")
    assert (profile.candidate_retention_k, profile.candidate_retention_random_m) == (k, 16)
    assert profile.sampling_policy_version == "top_k_lowest_cost_plus_uniform_random_v2"
    assert f"candidate_retention_k_evidence: {out.as_posix()}" in config.read_text()
    with pytest.raises(SystemExit, match="frozen"):
        module.main(["--freeze-k", "--trace-index", str(index), "--trace-config", str(config), "--out", str(tmp_path / "again.json")])
