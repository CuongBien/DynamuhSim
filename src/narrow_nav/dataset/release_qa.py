"""D18-QA release rules for dataset families.

Three classes, never mixed:

* **Exclude** simulator or infrastructure defects: invalid infrastructure (engine failure,
  interruption), schema/provenance mismatch, human penetration, unclassified solver contact,
  non-finite state, teleport and invalid onboard sensors (sensors are clean in simulation, so
  an invalid one is a simulator defect).
* **Keep** every valid mission outcome, collisions and timeouts included: the world model must
  see failures, or it learns that the future is always safe.
* **Keep and flag** a human held back by the motion guard for 25-249 substeps
  (``guard_blocked_minor``, D13-PROD 2026-12-06); 250 or more is a simulator defect (Exclude).
* **Flag only** the human response: the distance between the humans of the advance and stop
  branches. NC humans ignore the robot by design, so they get their own flag instead of a
  "no interaction" label.

Retries follow DATA_QA_PROTOCOL: only excluded (infrastructure-invalid or interrupted)
attempts may be retried; a valid failure is final. A deterministic simulator defect repeats
on a retry from the same seed, so its slot is filled from the over-collected reserve.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from typing import Any

from narrow_nav.dataset.action_branching import measure_branch_response_divergence

KEEP = "KEEP"
EXCLUDE = "EXCLUDE_INFRA"
# Reasons a retry from the same seed and config reproduces (deterministic simulation).
DETERMINISTIC_REASONS = frozenset(
    {
        "human_penetration",
        "unclassified_solver_contact",
        "non_finite_state",
        "teleport",
        "human_motion_guard_blocked",
    }
)
_P5_QUARANTINE_REASON = {
    "QUARANTINE_INFRA_CRASH": "invalid_infra",
    "QUARANTINE_SCHEMA_OR_PROVENANCE_ERROR": "schema_or_provenance_mismatch",
    "QUARANTINE_SENSOR_INVALID": "sensor_invalid",
}
_P5_PHYSICS_REASON = {
    "human_geometry_overlap": "human_penetration",
    "unclassified_solver_contact": "unclassified_solver_contact",
}


@dataclass(frozen=True, slots=True)
class ReleaseDecision:
    category: str  # KEEP or EXCLUDE_INFRA
    exclude_reasons: tuple[str, ...]
    mission_outcome: str | None  # P5 outcome label, kept whatever it is
    retry_eligible: bool
    retry_expected_to_repeat: bool
    checks: dict[str, Any] = field(default_factory=dict)
    # Keep-and-flag labels (never filters), e.g. ``guard_blocked_minor``.
    flags: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "category": self.category,
            "exclude_reasons": list(self.exclude_reasons),
            "flags": list(self.flags),
            "mission_outcome": self.mission_outcome,
            "retry_eligible": self.retry_eligible,
            "retry_expected_to_repeat": self.retry_expected_to_repeat,
            "checks": dict(self.checks),
        }


def classify_release(evidence: Mapping[str, Any], qa_config: Mapping[str, Any]) -> ReleaseDecision:
    """Classify one natural episode from its P5 evaluation and simulator evidence.

    ``evidence`` keys: ``p5_outcome_label``, ``data_validity_status``, ``quarantine_reasons``
    (all from ``evaluate_p5_episode``), ``interrupted`` (no final validity file),
    ``non_finite_state``, ``max_step_m`` (largest per-tick planar displacement per actor) and
    ``human_motion_blocked_substeps_by_actor`` (per human, the episode total of 2 ms substeps
    in which the motion guard held that human back:
    ``SimulationStepResult.human_motion_blocked_substeps_by_actor`` summed per human). The
    guard rule uses the maximum over humans, never a group total.
    """
    allowed = set(qa_config["exclude_reasons"])
    reasons: list[str] = []
    checks: dict[str, Any] = {}

    def add(reason: str) -> None:
        if reason not in allowed:
            raise ValueError(f"exclusion reason {reason!r} is not declared in the QA config")
        if reason not in reasons:
            reasons.append(reason)

    label = evidence.get("p5_outcome_label")
    validity = evidence.get("data_validity_status")
    if evidence.get("interrupted") or label == "INVALID_INFRA":
        add("invalid_infra")
    if label == "INVALID_SENSOR":
        add("sensor_invalid")
    if validity in _P5_QUARANTINE_REASON:
        add(_P5_QUARANTINE_REASON[validity])
    elif validity == "QUARANTINE_PHYSICS_ANOMALY":
        found = [
            _P5_PHYSICS_REASON[r]
            for r in evidence.get("quarantine_reasons", ())
            if r in _P5_PHYSICS_REASON
        ]
        if not found:
            raise ValueError("physics anomaly without a known quarantine reason")
        for reason in found:
            add(reason)
    elif validity not in (None, "VALID_KEEP_FOR_DATASET"):
        raise ValueError(f"unknown data validity status {validity!r}")
    if evidence.get("non_finite_state"):
        add("non_finite_state")

    threshold = qa_config.get("teleport_max_step_m")
    steps = evidence.get("max_step_m")
    if threshold is None:
        checks["teleport"] = "not_evaluated_threshold_pending"
    elif steps is None:
        checks["teleport"] = "not_evaluated_no_evidence"
    else:
        jumped = sorted(actor for actor, step in steps.items() if step > float(threshold))
        checks["teleport"] = {"threshold_m": float(threshold), "actors_over": jumped}
        if jumped:
            add("teleport")

    # D13-PROD: a human held back by the motion guard is stuck because of the simulator
    # (e.g. a swinging arm against a wall), not because of behaviour.
    flags: list[str] = []
    guard = qa_config["human_motion_guard"]
    minor, exclude = int(guard["flag_minor_min"]), int(guard["exclude_min"])
    per_human = evidence.get("human_motion_blocked_substeps_by_actor")
    if per_human is None:
        # Provisional (default rule): without per-human evidence the episode is kept and
        # flagged; a group total is never used in place of the per-human maximum.
        checks["human_motion_guard"] = "not_evaluated_no_evidence"
        flags.append("guard_not_evaluated")
    else:
        for human_id, count in per_human.items():
            if type(count) is not int or count < 0:
                raise ValueError(f"blocked substeps of {human_id} must be a nonnegative integer")
        worst = max(per_human.items(), key=lambda item: (item[1], item[0]), default=(None, 0))
        checks["human_motion_guard"] = {
            "unit": "substep_2ms",
            "aggregation": "max_over_humans",
            "max_blocked_substeps": worst[1],
            "max_human_id": worst[0],
            "flag_minor_min": minor,
            "exclude_min": exclude,
        }
        if worst[1] >= exclude:
            add("human_motion_guard_blocked")
        elif worst[1] >= minor:
            flags.append("guard_blocked_minor")

    excluded = bool(reasons)
    return ReleaseDecision(
        category=EXCLUDE if excluded else KEEP,
        exclude_reasons=tuple(reasons),
        mission_outcome=label,
        retry_eligible=excluded,
        retry_expected_to_repeat=excluded and all(r in DETERMINISTIC_REASONS for r in reasons),
        checks=checks,
        flags=tuple(flags),
    )


def guard_root_cause_strata(
    decisions: Iterable[tuple[Any, ReleaseDecision]], qa_config: Mapping[str, Any]
) -> list[dict[str, Any]]:
    """Pilot rule (D13-PROD): strata in which more than the configured fraction of families
    is excluded by the motion guard. Each needs a root-cause task; if it cannot be fixed, the
    cell is excluded by version with a stated limitation. Thresholds are never raised."""
    limit = float(qa_config["human_motion_guard"]["stratum_root_cause_fraction"])
    totals: dict[Any, list[int]] = {}
    for stratum, decision in decisions:
        counts = totals.setdefault(stratum, [0, 0])
        counts[0] += 1
        counts[1] += "human_motion_guard_blocked" in decision.exclude_reasons
    out = []
    for stratum, (total, guarded) in totals.items():
        if guarded / total > limit:
            out.append(
                {
                    "stratum": stratum,
                    "families": total,
                    "guard_excluded": guarded,
                    "fraction": guarded / total,
                    "action": "root_cause_task",
                }
            )
    return sorted(out, key=lambda item: repr(item["stratum"]))


def human_response_flag(
    advance_branch: Mapping[str, Any],
    stop_branch: Mapping[str, Any],
    cooperation_class: str,
    qa_config: Mapping[str, Any],
) -> dict[str, Any]:
    """Flag a real human response between the advance and stop branches of one family."""
    cfg = qa_config["human_response_flag"]
    expected = tuple(cfg["compare_branches"])
    names = (advance_branch["branch_name"], stop_branch["branch_name"])
    if names != expected:
        raise ValueError(f"human response flag compares {expected}, got {names}")
    divergence = measure_branch_response_divergence(dict(advance_branch), dict(stop_branch))
    value = float(divergence[cfg["metric"]])
    out: dict[str, Any] = {
        "metric": cfg["metric"],
        "value_m": value,
        "threshold_m": float(cfg["threshold_m"]),
        "max_human_delta_m": float(divergence["max_human_delta_m"]),
        "common_valid_steps": int(divergence["common_valid_steps"]),
    }
    if cooperation_class == cfg["noncooperative_class"]:
        out["human_response_flag"] = None
        out["class_flag"] = "noncooperative_by_design"
    else:
        out["human_response_flag"] = value > float(cfg["threshold_m"])
        out["class_flag"] = None
    return out
