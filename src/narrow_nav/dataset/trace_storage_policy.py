"""D11-STORAGE: per-episode MPPI trace storage profile, chosen by the writer from the plan.

Pilot (09.13, ``phase="pilot"``): every episode of every split uses the full profile. From
production (09.14, ``phase="production"``) on:

* fixed evaluation splits (``val_id``, ``test_id``, ``test_ood``; ``validation``/``test`` in
  ``p1-v1`` plans) keep every candidate (``pilot_full_p23``);
* ``train`` uses the compact profile, except a 5 % audit sample chosen by hashing
  ``branch_family_id`` (no RNG: Local, Colab and resumed runs pick the same families);
* every anchor tick keeps its full plan in every profile (``MPPITraceRecorder``
  ``full_retention_ticks``), so the 4a ``mppi_sampled_candidate`` draw can be checked.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from hashlib import sha256
from pathlib import Path
from typing import Any

import numpy as np

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.navigation.trace import MPPITraceReader, MPPITraceStorageProfile


def load_trace_storage_policy(path: Path) -> dict[str, Any]:
    from omegaconf import OmegaConf

    raw = OmegaConf.to_container(OmegaConf.load(path), resolve=True)
    if not isinstance(raw, dict) or raw.get("schema_version") != 1:
        raise ConfigurationError("trace storage policy must have schema_version 1")
    full, compact = set(raw["full_splits"]), set(raw["compact_splits"])
    if full & compact:
        raise ConfigurationError("a split cannot be both full and compact")
    audit = raw["train_audit"]
    if audit["key"] != "branch_family_id":
        raise ConfigurationError("the train audit sample is keyed by branch_family_id")
    modulus, residue = audit["modulus"], audit["residue"]
    if type(modulus) is not int or modulus < 1 or type(residue) is not int or not 0 <= residue < modulus:
        raise ConfigurationError("train_audit needs integer modulus >= 1 and 0 <= residue < modulus")
    if raw.get("anchor_tick_full_retention") is not True:
        raise ConfigurationError("anchor ticks must keep the full trace (D11-STORAGE)")
    if raw.get("phases") != {"pilot": "all_full", "production": "by_split"}:
        raise ConfigurationError("phases must be {pilot: all_full, production: by_split}")
    trace_config = Path(raw["trace_config"])
    if not trace_config.is_absolute():
        trace_config = Path(__file__).resolve().parents[3] / trace_config
    profiles = OmegaConf.to_container(OmegaConf.load(trace_config), resolve=True)["profiles"]
    for key in ("full_profile", "compact_profile"):
        entry = profiles[raw[key]]
        if entry.get("deprecated") or entry.get("researcher_approved_for_production") is not True:
            raise ConfigurationError(
                f"{key} {raw[key]!r} must be researcher-approved and not deprecated"
            )
    return raw


def train_audit_bucket(branch_family_id: str, modulus: int) -> int:
    """``int(sha256(utf-8(branch_family_id)), 16) % modulus``."""
    if not isinstance(branch_family_id, str) or not branch_family_id:
        raise ContractError("branch_family_id must be a non-empty string")
    return int(sha256(branch_family_id.encode("utf-8")).hexdigest(), 16) % modulus


TRACE_PHASES = ("pilot", "production")


def select_trace_profile(
    record: Mapping[str, Any], policy: Mapping[str, Any], *, phase: str
) -> dict[str, Any]:
    """Storage profile of one plan record (any member of a family gets the same answer)."""
    if phase not in TRACE_PHASES:
        raise ContractError(f"trace storage phase must be one of {TRACE_PHASES}, got {phase!r}")
    split = record.get("split")
    family = record["branch_family_id"]
    audit = policy["train_audit"]
    if phase == "pilot":
        return {"profile": policy["full_profile"], "reason": "pilot_all_full", "split": split}
    if split in policy["full_splits"]:
        return {"profile": policy["full_profile"], "reason": "evaluation_split", "split": split}
    if split in policy["compact_splits"]:
        bucket = train_audit_bucket(family, audit["modulus"])
        if bucket == audit["residue"]:
            return {
                "profile": policy["full_profile"],
                "reason": "train_audit_sample",
                "split": split,
                "audit_bucket": bucket,
            }
        return {
            "profile": policy["compact_profile"],
            "reason": "train_compact",
            "split": split,
            "audit_bucket": bucket,
        }
    raise ContractError(f"split {split!r} has no trace storage rule")


def check_profile_matches_policy(
    record: Mapping[str, Any],
    profile: MPPITraceStorageProfile,
    policy: Mapping[str, Any],
    *,
    phase: str,
) -> None:
    """Writer guard: refuse to record an episode with a profile the policy does not assign."""
    expected = select_trace_profile(record, policy, phase=phase)["profile"]
    if profile.profile_name != expected:
        raise ContractError(
            f"family {record['branch_family_id']} ({record.get('split')}) must use trace profile "
            f"{expected!r}, not {profile.profile_name!r}"
        )


def verify_mppi_sampled_provenance(
    branch: Mapping[str, Any],
    natural_trace: MPPITraceReader,
    *,
    control_dt_ns: int,
    include_structured_candidates: bool,
) -> dict[str, Any]:
    """Recheck a 4a ``mppi_sampled_candidate`` branch from the anchor plan kept in full in
    the trace of its natural episode.

    1. the anchor plan bytes reproduce the MPPI part of the branch ``prefix_fingerprint``;
    2. the uniform draw over the feasible random samples, replayed with the recorded seed,
       gives the recorded candidate index;
    3. that sample equals the candidate controls of the branch, bit for bit.
    """
    from narrow_nav.dataset.action_branching import (
        _hash_canonical,
        select_mppi_sampled_candidate_index,
    )

    if branch.get("candidate_source_kind") != "mppi_sampled":
        raise ContractError("provenance check applies to mppi_sampled branches only")
    anchor_ns = int(branch["anchor_time_ns"])
    if anchor_ns % control_dt_ns:
        raise ContractError("anchor time is not on the control grid")
    anchor = natural_trace.anchor_plan(anchor_ns // control_dt_ns)
    rec = anchor["plan_record"]
    mppi_fp = {
        "optimized_controls_sha256": sha256(
            np.ascontiguousarray(anchor["optimized_controls"]).tobytes()
        ).hexdigest(),
        "sampled_controls_sha256": sha256(
            np.ascontiguousarray(anchor["sampled_controls"]).tobytes()
        ).hexdigest(),
        "candidate_costs_sha256": sha256(
            np.ascontiguousarray(anchor["candidate_costs"]).tobytes()
        ).hexdigest(),
        "cmd_filtered": list(rec["cmd_filtered"]),
    }
    if _hash_canonical(mppi_fp) != branch["prefix_fingerprint"]["mppi_controller_sha256"]:
        raise ContractError("anchor plan in the natural trace does not match the prefix fingerprint")
    selection = branch["alternative_selection"]
    pick = select_mppi_sampled_candidate_index(
        np.asarray(anchor["action_feasibility_mask"], dtype=bool),
        seed=int(selection["candidate_sampling_seed"]),
        include_structured_candidates=include_structured_candidates,
    )
    if pick["candidate_index"] != selection["candidate_index"]:
        raise ContractError(
            f"replayed 4a draw gives index {pick['candidate_index']}, "
            f"branch records {selection['candidate_index']}"
        )
    sample = np.asarray(anchor["sampled_controls"][pick["candidate_index"]], dtype=np.float64)
    proposed = np.asarray(branch["future_10hz"]["proposed_candidate_10hz"], dtype=np.float64)
    if sample.shape != proposed.shape or sample.tobytes() != proposed.tobytes():
        raise ContractError("4a candidate controls differ from the anchor sample")
    return {
        "verified": True,
        "anchor_tick": int(rec["tick"]),
        "candidate_index": pick["candidate_index"],
        "eligible_count": pick["eligible_count"],
        "fallback_to_all_random_samples": pick["fallback_to_all_random_samples"],
    }


def _gate_failure(gate: str, failures: list[str]) -> None:
    if failures:
        # A failed gate is a bug to fix, never a threshold to relax (D11-STORAGE addendum).
        raise ContractError(f"{gate} failed ({len(failures)}): " + "; ".join(failures[:10]))


def pilot_storage_gate(
    *,
    pilot_traces: Iterable[tuple[Mapping[str, Any], MPPITraceReader]],
    sampled_branches: Iterable[tuple[Mapping[str, Any], MPPITraceReader]],
    plan_records: Iterable[Mapping[str, Any]],
    policy: Mapping[str, Any],
    control_dt_ns: int,
    include_structured_candidates: bool,
) -> dict[str, Any]:
    """Pilot gate (100 %): every trace verifies and is full, every 4a family passes the
    provenance check, and the production profile choice (dry run) is consistent for every
    family of the plan."""
    failures: list[str] = []
    warnings: dict[str, int] = {}
    traces = 0
    for record, reader in pilot_traces:
        traces += 1
        try:
            report = reader.verify_integrity()
            for warning in report["warnings"]:
                warnings[warning] = warnings.get(warning, 0) + 1
            expected = select_trace_profile(record, policy, phase="pilot")["profile"]
            if report["storage_profile"] != expected:
                failures.append(
                    f"{record['branch_family_id']}: pilot trace uses {report['storage_profile']}"
                )
        except ContractError as exc:
            failures.append(f"{record.get('branch_family_id')}: {exc}")
    families_4a = 0
    for branch, natural in sampled_branches:
        families_4a += 1
        try:
            verify_mppi_sampled_provenance(
                branch,
                natural,
                control_dt_ns=control_dt_ns,
                include_structured_candidates=include_structured_candidates,
            )
        except ContractError as exc:
            failures.append(f"4a {branch.get('branch_family_id')}: {exc}")
    choices: dict[str, str] = {}
    counts: dict[str, int] = {}
    for record in plan_records:
        family = record["branch_family_id"]
        try:
            choice = select_trace_profile(record, policy, phase="production")
        except ContractError as exc:
            failures.append(f"plan {family}: {exc}")
            continue
        if choices.setdefault(family, choice["reason"]) != choice["reason"]:
            failures.append(f"plan family {family} gets two production profiles")
        counts[choice["reason"]] = counts.get(choice["reason"], 0) + 1
    if traces == 0:
        failures.append("no pilot trace was checked")
    _gate_failure("pilot storage gate", failures)
    return {
        "gate": "pilot_storage",
        "traces_verified": traces,
        "families_4a_verified": families_4a,
        "plan_families": len(choices),
        "production_dry_run_records_by_reason": counts,
        "warnings": warnings,
    }


def production_shard_gate(
    *,
    shard: Iterable[tuple[Mapping[str, Any], MPPITraceReader]],
    policy: Mapping[str, Any],
) -> dict[str, Any]:
    """First production shard gate: every trace uses the profile the policy assigns, and every
    train audit family has a full trace (all candidates)."""
    failures: list[str] = []
    audit_full = 0
    episodes = 0
    for record, reader in shard:
        episodes += 1
        choice = select_trace_profile(record, policy, phase="production")
        storage = reader.manifest["storage_profile"]
        if storage["profile_name"] != choice["profile"]:
            failures.append(
                f"{record['branch_family_id']} ({choice['split']}): {storage['profile_name']} "
                f"instead of {choice['profile']}"
            )
        if choice["reason"] == "train_audit_sample":
            if storage["candidate_retention_mode"] != "all":
                failures.append(f"{record['branch_family_id']}: train audit trace is not full")
            else:
                audit_full += 1
    if episodes == 0:
        failures.append("empty shard")
    _gate_failure("production shard gate", failures)
    return {"gate": "production_shard", "episodes": episodes, "train_audit_full": audit_full}
