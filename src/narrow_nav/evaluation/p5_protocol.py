"""TASK 09.10 P5 termination, wait-vs-deadlock, interaction events & evaluation protocol.

Strictly engine-independent (never imports MuJoCo). Uses GT traces strictly for
post-execution offline evaluation and QA — NEVER as controller or WM inference inputs.

Key scientific guarantees:
1. Preserves exact PBL6 P5 literal criteria (``d < 0.30 m``, ``v < 0.05 m/s`` for ``> 5.0 s``)
   without silently altering thresholds, while transparently separating valid yielding
   (``intentional_wait`` capped at ``max_intentional_wait_s``) from true ``deadlock``.
2. Enforces strict safety precedence: any 2 ms substep ``robot_wall`` or ``robot_human``
   contact in the same tick as goal arrival prevents reporting ``S = 1``.
3. Reports explicit formulas, SI units, denominators, distance conventions, and statuses
   (``finite`` / ``no_predicted_contact`` / ``no_humans_in_scene`` / ``unavailable``) for all P5 metrics.
4. Separates 4 orthogonal axes:
   - ``scene_feasibility_status`` (from P1, invariant to policy outcome),
   - ``mission_outcome`` (policy task result),
   - ``data_validity_status`` (valid policy failures KEPT; infra/physics/sensor/schema anomalies QUARANTINED),
   - ``valid_window_eligibility`` (exact prefix up to terminal/anomaly, never fabricating post-terminal states).
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from hashlib import sha256
from itertools import pairwise
from math import ceil, dist, hypot
from pathlib import Path
from statistics import fmean
from typing import Any, Literal

from omegaconf import OmegaConf

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.types import NS_PER_SECOND
from narrow_nav.core.validation import positive

from .metrics import contacts_by_kind, distribution, ttc

P5_SCHEMA_VERSION = 1

SceneFeasibilityStatus = Literal[
    "SPATIALLY_FEASIBLE",
    "TEMPORALLY_FEASIBLE",
    "INFEASIBLE_UNDER_DECLARED_CONSTRAINTS",
    "UNKNOWN",
    "UNSPECIFIED",
]

MissionOutcome = Literal[
    "TASK_SUCCESS",
    "POLICY_SAFETY_FAILURE",
    "POLICY_DEADLOCK_FAILURE",
    "POLICY_TIMEOUT_FAILURE",
    "POLICY_INCOMPLETE",
    "NOT_EVALUABLE_SENSOR_INVALID",
    "NOT_EVALUABLE_RUNTIME_FAILED",
]

DataValidityStatus = Literal[
    "VALID_KEEP_FOR_DATASET",
    "QUARANTINE_SENSOR_INVALID",
    "QUARANTINE_PHYSICS_ANOMALY",
    "QUARANTINE_SCHEMA_OR_PROVENANCE_ERROR",
    "QUARANTINE_INFRA_CRASH",
]


@dataclass(frozen=True, slots=True)
class P5ProtocolConfig:
    """Resolved, checksummed TASK 09.10 P5 termination & evaluation configuration."""

    profile_id: str
    config_sha256: str
    provisional_pending_researcher_approval: bool
    goal_tolerance_m: float
    goal_comparison: Literal["strict_lt", "le"]
    terminate_on_contact: bool
    contact_precedence_over_goal: bool
    timeout_factor: float
    timeout_reference_speed_mps: float
    terminate_on_deadlock: bool
    p5_deadlock_speed_mps: float
    p5_deadlock_duration_s: float
    progress_eps_m: float
    observed_stall_speed_mps: float
    legacy_stall_speed_mps: float
    max_intentional_wait_s: float
    wait_justification_radius_m: float
    wait_human_active_speed_mps: float
    mutual_standoff_distance_m: float
    mutual_standoff_human_speed_mps: float
    ac_definition_status: str
    near_miss_edge_clearance_m: float
    near_miss_ttc_s: float
    passage_open_clearance_increase_m: float
    psc_primary_threshold_m: float
    psc_narrow_threshold_m: float
    psc_primary_distance_convention: Literal["edge_clearance_m", "center_distance_m"]
    dh_min_threshold_general_m: float
    dh_min_threshold_narrow_m: float
    spl_quality_grade_threshold: float
    plr_formula: str
    stl_status: str


def load_p5_protocol_config(path: Path) -> P5ProtocolConfig:
    """Load and validate ``configs/evaluation/p5_protocol_v1.yaml`` with SHA-256."""
    raw = path.read_bytes()
    digest = sha256(raw).hexdigest()
    data = OmegaConf.to_container(
        OmegaConf.load(path), resolve=True, throw_on_missing=True
    )
    if not isinstance(data, dict) or data.get("schema_version") != 1:
        raise ConfigurationError("p5_protocol config requires schema_version=1")

    term = data["termination"]
    wait = data["wait_vs_deadlock"]
    ce = data["contacts_and_events"]
    qm = data["quality_metrics"]

    goal_cmp = str(term["goal_comparison"])
    if goal_cmp not in ("strict_lt", "le"):
        raise ConfigurationError(f"unsupported goal_comparison {goal_cmp!r}")
    psc_conv = str(qm["psc_primary_distance_convention"])
    if psc_conv not in ("edge_clearance_m", "center_distance_m"):
        raise ConfigurationError(
            f"unsupported psc_primary_distance_convention {psc_conv!r}"
        )

    return P5ProtocolConfig(
        profile_id=str(data["profile_id"]),
        config_sha256=digest,
        provisional_pending_researcher_approval=bool(
            data["provisional_pending_researcher_approval"]
        ),
        goal_tolerance_m=positive(float(term["goal_tolerance_m"]), "goal_tolerance_m"),
        goal_comparison=goal_cmp,  # type: ignore[arg-type]
        terminate_on_contact=bool(term["terminate_on_contact"]),
        contact_precedence_over_goal=bool(term["contact_precedence_over_goal"]),
        timeout_factor=positive(float(term["timeout_factor"]), "timeout_factor"),
        timeout_reference_speed_mps=positive(
            float(term["timeout_reference_speed_mps"]), "timeout_reference_speed_mps"
        ),
        terminate_on_deadlock=bool(term["terminate_on_deadlock"]),
        p5_deadlock_speed_mps=positive(
            float(term["p5_deadlock_speed_mps"]), "p5_deadlock_speed_mps"
        ),
        p5_deadlock_duration_s=positive(
            float(term["p5_deadlock_duration_s"]), "p5_deadlock_duration_s"
        ),
        progress_eps_m=positive(float(term["progress_eps_m"]), "progress_eps_m"),
        observed_stall_speed_mps=positive(
            float(wait["observed_stall_speed_mps"]), "observed_stall_speed_mps"
        ),
        legacy_stall_speed_mps=positive(
            float(wait["legacy_stall_speed_mps"]), "legacy_stall_speed_mps"
        ),
        max_intentional_wait_s=positive(
            float(wait["max_intentional_wait_s"]), "max_intentional_wait_s"
        ),
        wait_justification_radius_m=positive(
            float(wait["wait_justification_radius_m"]), "wait_justification_radius_m"
        ),
        wait_human_active_speed_mps=positive(
            float(wait["wait_human_active_speed_mps"]), "wait_human_active_speed_mps"
        ),
        mutual_standoff_distance_m=positive(
            float(wait["mutual_standoff_distance_m"]), "mutual_standoff_distance_m"
        ),
        mutual_standoff_human_speed_mps=positive(
            float(wait["mutual_standoff_human_speed_mps"]),
            "mutual_standoff_human_speed_mps",
        ),
        ac_definition_status=str(ce["ac_definition_status"]),
        near_miss_edge_clearance_m=positive(
            float(ce["near_miss_edge_clearance_m"]), "near_miss_edge_clearance_m"
        ),
        near_miss_ttc_s=positive(float(ce["near_miss_ttc_s"]), "near_miss_ttc_s"),
        passage_open_clearance_increase_m=positive(
            float(ce["passage_open_clearance_increase_m"]),
            "passage_open_clearance_increase_m",
        ),
        psc_primary_threshold_m=positive(
            float(qm["psc_primary_threshold_m"]), "psc_primary_threshold_m"
        ),
        psc_narrow_threshold_m=positive(
            float(qm["psc_narrow_threshold_m"]), "psc_narrow_threshold_m"
        ),
        psc_primary_distance_convention=psc_conv,  # type: ignore[arg-type]
        dh_min_threshold_general_m=positive(
            float(qm["dh_min_threshold_general_m"]), "dh_min_threshold_general_m"
        ),
        dh_min_threshold_narrow_m=positive(
            float(qm["dh_min_threshold_narrow_m"]), "dh_min_threshold_narrow_m"
        ),
        spl_quality_grade_threshold=positive(
            float(qm["spl_quality_grade_threshold"]), "spl_quality_grade_threshold"
        ),
        plr_formula=str(qm["plr_formula"]),
        stl_status=str(qm["stl_status"]),
    )


def compute_p5_timeout_budget_ns(
    shortest_feasible_path_m: float,
    *,
    reference_speed_mps: float = 0.35,
    timeout_factor: float = 2.0,
    control_dt_ns: int = 50_000_000,
) -> tuple[int, int]:
    """Compute P5 timeout budget ``T_max = ceil_to_tick(S_path / v_ref * factor)``.

    Returns ``(duration_ns, max_ticks)`` rounded up to an exact multiple of ``control_dt_ns``.
    """
    s_path = positive(float(shortest_feasible_path_m), "shortest_feasible_path_m")
    v_ref = positive(float(reference_speed_mps), "reference_speed_mps")
    factor = positive(float(timeout_factor), "timeout_factor")
    if control_dt_ns <= 0:
        raise ConfigurationError("control_dt_ns must be positive")
    raw_seconds = (s_path / v_ref) * factor
    max_ticks = max(1, ceil((raw_seconds * NS_PER_SECOND - 1e-6) / control_dt_ns))
    return max_ticks * control_dt_ns, max_ticks


def goal_distance_satisfied(
    distance_m: float,
    *,
    goal_tolerance_m: float,
    comparison: Literal["strict_lt", "le"] = "strict_lt",
) -> bool:
    """Check P5 goal condition (``< 0.30 m`` for P5, or ``<=`` for legacy smoke)."""
    return (
        distance_m < goal_tolerance_m
        if comparison == "strict_lt"
        else distance_m <= goal_tolerance_m
    )


def _robot_speed(row: dict[str, Any]) -> float:
    vx, vy = row["robot"]["velocity"]
    return hypot(float(vx), float(vy))


def _human_context_for_wait(
    row: dict[str, Any],
    cfg: P5ProtocolConfig,
) -> tuple[bool, bool]:
    """Offline GT physical context for classifying a low-speed tick.

    Returns ``(has_active_moving_nearby_human, has_mutual_standoff_human)``.
    Used strictly in post-hoc QA evaluation and simulator termination guard —
    NEVER exposed to robot policy or WM inference.
    """
    rx, ry = row["robot"]["xy"]
    active_nearby = False
    mutual_standoff = False
    for human in row["humans"].values():
        hx, hy = human["xy"]
        hvx, hvy = human["velocity"]
        d_c = hypot(float(hx) - float(rx), float(hy) - float(ry))
        h_spd = hypot(float(hvx), float(hvy))
        if d_c <= cfg.wait_justification_radius_m and h_spd >= cfg.wait_human_active_speed_mps:
            active_nearby = True
        if d_c <= cfg.mutual_standoff_distance_m and h_spd < cfg.mutual_standoff_human_speed_mps:
            mutual_standoff = True
    return active_nearby, mutual_standoff


def analyze_wait_and_deadlock(
    rows: Sequence[dict[str, Any]],
    *,
    robot_goal_xy: tuple[float, float],
    dt_s: float,
    config: P5ProtocolConfig,
) -> dict[str, Any]:
    """Separate observed stall, intentional wait, literal P5 freeze, and true deadlock.

    Evaluates every post-reset tick ``rows[1:]`` using the exact PBL6 P5 speed threshold
    (``v < 0.05 m/s`` continuously for ``> 5.0 s``) WITHOUT altering the threshold, while
    distinguishing justified yielding waits (bounded by ``max_intentional_wait_s``) from
    unjustified stalls and mutual standoffs.
    """
    if len(rows) <= 1:
        return {
            "fp_p5_literal": 0,
            "fp_effective_deadlock": 0,
            "is_deadlock": False,
            "deadlock_type": None,
            "first_p5_literal_freeze_ns": None,
            "first_effective_deadlock_ns": None,
            "observed_stall_s": 0.0,
            "observed_stall_legacy_v002_s": 0.0,
            "intentional_wait_s": 0.0,
            "unjustified_stall_s": 0.0,
            "longest_low_speed_streak_s": 0.0,
            "longest_unjustified_stall_streak_s": 0.0,
            "longest_progress_freeze_s": 0.0,
            "wait_events": [],
            "per_tick_states": [],
            "measured_duration_s": 0.0,
        }

    low_speed_streak = 0
    longest_low_speed = 0
    unjustified_streak = 0
    longest_unjustified = 0
    wait_streak = 0
    mutual_standoff_streak = 0

    best_goal_dist = dist(rows[0]["robot"]["xy"], robot_goal_xy)
    progress_freeze_streak = 0
    longest_progress_freeze = 0

    observed_stall_ticks = 0
    legacy_stall_ticks = 0
    intentional_wait_ticks = 0
    unjustified_stall_ticks = 0

    fp_p5_literal = 0
    first_literal_ns: int | None = None
    fp_effective = 0
    first_effective_ns: int | None = None
    deadlock_type: str | None = None

    wait_events: list[dict[str, Any]] = []
    per_tick_states: list[dict[str, Any]] = []

    in_streak = False
    streak_start_ns = 0
    streak_justified_ticks = 0
    streak_unjustified_ticks = 0
    streak_mutual_ticks = 0
    streak_max_wait_hit = False

    def _close_streak(end_ns: int, resumed: bool) -> None:
        nonlocal in_streak
        if not in_streak:
            return
        dur_s = (streak_justified_ticks + streak_unjustified_ticks) * dt_s
        if streak_max_wait_hit:
            cls = "intentional_wait_exceeded_max"
        elif streak_mutual_ticks * dt_s > config.p5_deadlock_duration_s + 1e-12:
            cls = "mutual_standoff_deadlock"
        elif streak_unjustified_ticks * dt_s > config.p5_deadlock_duration_s + 1e-12:
            cls = "unjustified_stall_deadlock"
        elif streak_justified_ticks > 0 and resumed:
            cls = "intentional_wait_resumed"
        elif streak_justified_ticks > 0:
            cls = "intentional_wait_active_at_end"
        else:
            cls = "brief_observed_stall"
        wait_events.append(
            {
                "start_ns": streak_start_ns,
                "end_ns": end_ns,
                "duration_s": round(dur_s, 6),
                "justified_wait_s": round(streak_justified_ticks * dt_s, 6),
                "unjustified_stall_s": round(streak_unjustified_ticks * dt_s, 6),
                "resumed_motion": resumed,
                "classification": cls,
            }
        )
        in_streak = False

    for row in rows[1:]:
        t_ns = int(row["time_ns"])
        spd = _robot_speed(row)
        rem = dist(row["robot"]["xy"], robot_goal_xy)
        made_progress = (best_goal_dist - rem) > config.progress_eps_m
        if made_progress:
            best_goal_dist = rem
            progress_freeze_streak = 0
        else:
            progress_freeze_streak += 1
            longest_progress_freeze = max(longest_progress_freeze, progress_freeze_streak)

        if spd < config.legacy_stall_speed_mps:
            legacy_stall_ticks += 1

        is_low_speed = spd < config.p5_deadlock_speed_mps
        if is_low_speed:
            observed_stall_ticks += 1
            low_speed_streak += 1
            longest_low_speed = max(longest_low_speed, low_speed_streak)

            if not in_streak:
                in_streak = True
                streak_start_ns = t_ns
                streak_justified_ticks = 0
                streak_unjustified_ticks = 0
                streak_mutual_ticks = 0
                streak_max_wait_hit = False

            # Literal P5 rule: strictly > 5.0 s at v < 0.05 m/s (never modified).
            if low_speed_streak * dt_s > config.p5_deadlock_duration_s + 1e-12:
                fp_p5_literal = 1
                if first_literal_ns is None:
                    first_literal_ns = t_ns

            # Causal decision signal (schedule or MPPI safety shield) + offline GT active human check.
            policy_yield_signal = bool(row.get("intentional_wait", False)) or (
                row.get("safety_override_reason")
                in (
                    "human_proximity_shield",
                    "lidar_proximity_shield",
                    "infeasible_all_candidates_blocked",
                )
            )
            active_nearby_human, mutual_standoff_human = _human_context_for_wait(
                row, config
            )

            # A wait tick is justified iff policy/schedule is yielding while at least one
            # nearby human is actively moving/clearing (not a full mutual standoff where all
            # nearby humans are also stalled) AND continuous wait <= max_intentional_wait_s.
            wait_within_cap = (wait_streak + 1) * dt_s <= (
                config.max_intentional_wait_s + 1e-12
            )
            justified_wait = (
                policy_yield_signal
                and active_nearby_human
                and wait_within_cap
            )

            if mutual_standoff_human and not active_nearby_human:
                mutual_standoff_streak += 1
                streak_mutual_ticks += 1
            else:
                mutual_standoff_streak = 0

            if justified_wait:
                intentional_wait_ticks += 1
                wait_streak += 1
                streak_justified_ticks += 1
                unjustified_streak = 0
                tick_state = "intentional_wait"
            else:
                unjustified_stall_ticks += 1
                unjustified_streak += 1
                longest_unjustified = max(longest_unjustified, unjustified_streak)
                streak_unjustified_ticks += 1
                if policy_yield_signal and active_nearby_human and not wait_within_cap:
                    streak_max_wait_hit = True
                    tick_state = "deadlock_max_wait_exceeded"
                    fp_effective = 1
                    if first_effective_ns is None:
                        first_effective_ns = t_ns
                    if deadlock_type is None:
                        deadlock_type = "max_wait_exceeded"
                elif mutual_standoff_streak * dt_s > config.p5_deadlock_duration_s + 1e-12:
                    tick_state = "deadlock_mutual_standoff"
                    fp_effective = 1
                    if first_effective_ns is None:
                        first_effective_ns = t_ns
                    if deadlock_type is None:
                        deadlock_type = "mutual_standoff"
                elif unjustified_streak * dt_s > config.p5_deadlock_duration_s + 1e-12:
                    tick_state = "deadlock_no_progress"
                    fp_effective = 1
                    if first_effective_ns is None:
                        first_effective_ns = t_ns
                    if deadlock_type is None:
                        deadlock_type = "no_progress_stuck"
                else:
                    tick_state = "observed_stall"
        else:
            _close_streak(t_ns, resumed=True)
            low_speed_streak = 0
            unjustified_streak = 0
            wait_streak = 0
            mutual_standoff_streak = 0
            tick_state = "moving"

        per_tick_states.append(
            {
                "time_ns": t_ns,
                "speed_mps": round(spd, 6),
                "state": tick_state,
                "is_deadlock": bool(fp_effective),
                "low_speed_streak_s": round(low_speed_streak * dt_s, 6),
                "unjustified_stall_streak_s": round(unjustified_streak * dt_s, 6),
            }
        )

    _close_streak(int(rows[-1]["time_ns"]), resumed=False)

    return {
        "fp_p5_literal": fp_p5_literal,
        "fp_effective_deadlock": fp_effective,
        "is_deadlock": bool(fp_effective),
        "deadlock_type": deadlock_type,
        "first_p5_literal_freeze_ns": first_literal_ns,
        "first_effective_deadlock_ns": first_effective_ns,
        "observed_stall_s": round(observed_stall_ticks * dt_s, 6),
        "observed_stall_legacy_v002_s": round(legacy_stall_ticks * dt_s, 6),
        "intentional_wait_s": round(intentional_wait_ticks * dt_s, 6),
        "unjustified_stall_s": round(unjustified_stall_ticks * dt_s, 6),
        "longest_low_speed_streak_s": round(longest_low_speed * dt_s, 6),
        "longest_unjustified_stall_streak_s": round(longest_unjustified * dt_s, 6),
        "longest_progress_freeze_s": round(longest_progress_freeze * dt_s, 6),
        "wait_events": wait_events,
        "per_tick_states": per_tick_states,
        "measured_duration_s": round((len(rows) - 1) * dt_s, 6),
    }


def _vector_motion_stats(
    rows: Sequence[dict[str, Any]], dt_s: float
) -> dict[str, Any]:
    """Compute robot path length, speed, vector acceleration, speed jerk & vector jerk."""
    robot = [r["robot"] for r in rows]
    speeds = [hypot(*s["velocity"]) for s in robot]
    path_length_m = sum(dist(a["xy"], b["xy"]) for a, b in pairwise(robot))
    acc_vecs = [
        (
            (b["velocity"][0] - a["velocity"][0]) / dt_s,
            (b["velocity"][1] - a["velocity"][1]) / dt_s,
        )
        for a, b in pairwise(robot)
    ]
    acc_mags = [hypot(ax, ay) for ax, ay in acc_vecs]
    jerk_speed = [
        abs(c - 2.0 * b + a) / (dt_s * dt_s)
        for a, b, c in zip(speeds, speeds[1:], speeds[2:], strict=False)
    ]
    jerk_vec = [
        hypot(b[0] - a[0], b[1] - a[1]) / dt_s for a, b in pairwise(acc_vecs)
    ]
    return {
        "path_length_m": {
            "value": float(path_length_m),
            "unit": "m",
            "denominator_steps": max(0, len(robot) - 1),
        },
        "speed_mps": {
            "summary": distribution(speeds),
            "unit": "m/s",
            "denominator_ticks": len(speeds),
        },
        "acceleration_mps2": {
            "summary": distribution(acc_mags),
            "mean": float(fmean(acc_mags)) if acc_mags else None,
            "unit": "m/s^2",
            "denominator_intervals": len(acc_mags),
        },
        "jerk_speed_mps3": {
            "summary": distribution(jerk_speed),
            "mean": float(fmean(jerk_speed)) if jerk_speed else None,
            "unit": "m/s^3",
            "formula": "abs(speed[k+1] - 2*speed[k] + speed[k-1]) / dt^2",
            "denominator_intervals": len(jerk_speed),
        },
        "jerk_vector_mps3": {
            "summary": distribution(jerk_vec),
            "mean": float(fmean(jerk_vec)) if jerk_vec else None,
            "unit": "m/s^3",
            "formula": "norm(acc_vec[k] - acc_vec[k-1]) / dt",
            "denominator_intervals": len(jerk_vec),
        },
    }


def _social_and_interaction_events(
    rows: Sequence[dict[str, Any]],
    *,
    radii: dict[str, float],
    dt_s: float,
    config: P5ProtocolConfig,
    robot_contact_ticks_ns: set[int],
) -> dict[str, Any]:
    """Compute PSC (both compliance & violation, both center & edge, 0.45/0.50 m), DH_min, TTC & near-miss."""
    n_post = max(0, len(rows) - 1)
    has_humans = bool(rows) and bool(rows[0]["humans"])
    if not has_humans or n_post == 0:
        status = "no_humans_in_scene" if not has_humans else "unavailable"
        return {
            "has_humans": has_humans,
            "denominator_ticks": n_post,
            "evaluated_pairs": 0,
            "dh_min": {
                "min_center_distance_m": None,
                "min_edge_clearance_m": None,
                "unit": "m",
                "status": status,
            },
            "psc": {
                "status": status,
                "denominator_ticks": n_post,
                "primary_threshold_m": config.psc_primary_threshold_m,
                "primary_distance_convention": config.psc_primary_distance_convention,
                "compliance_rate_edge_045": None,
                "violation_rate_edge_045": None,
                "compliance_rate_edge_050": None,
                "violation_rate_edge_050": None,
                "compliance_rate_center_045": None,
                "violation_rate_center_045": None,
                "compliance_rate_center_050": None,
                "violation_rate_center_050": None,
            },
            "ttc": {
                "min_ttc_s": None,
                "unit": "s",
                "status": status,
                "evaluated_pairs": 0,
                "finite_pair_count": 0,
            },
            "near_miss_events": [],
            "passage_opening_events": [],
        }

    r_robot = float(radii["robot"])
    all_center_d: list[float] = []
    all_edge_d: list[float] = []
    finite_ttcs: list[float] = []
    evaluated_pairs = 0

    viol_edge_045 = 0
    viol_edge_050 = 0
    viol_center_045 = 0
    viol_center_050 = 0

    near_miss_events: list[dict[str, Any]] = []
    passage_opening_events: list[dict[str, Any]] = []
    prev_min_edge: float | None = None
    had_tight_pass = False

    for row in rows[1:]:
        t_ns = int(row["time_ns"])
        rx, ry = row["robot"]["xy"]
        rvx, rvy = row["robot"]["velocity"]

        tick_min_center = float("inf")
        tick_min_edge = float("inf")
        tick_min_ttc: float | None = None

        for pid, human in row["humans"].items():
            hx, hy = human["xy"]
            hvx, hvy = human["velocity"]
            rel = (float(hx) - float(rx), float(hy) - float(ry))
            vel = (float(hvx) - float(rvx), float(hvy) - float(rvy))
            r_sum = r_robot + float(radii[pid])
            d_c = hypot(*rel)
            d_e = d_c - r_sum
            evaluated_pairs += 1
            all_center_d.append(d_c)
            all_edge_d.append(d_e)
            tick_min_center = min(tick_min_center, d_c)
            tick_min_edge = min(tick_min_edge, d_e)
            h_ttc = ttc(rel, vel, r_sum)
            if h_ttc is not None:
                finite_ttcs.append(h_ttc)
                tick_min_ttc = h_ttc if tick_min_ttc is None else min(tick_min_ttc, h_ttc)

        if tick_min_edge <= config.psc_primary_threshold_m:
            viol_edge_045 += 1
        if tick_min_edge <= config.psc_narrow_threshold_m:
            viol_edge_050 += 1
        if tick_min_center <= config.psc_primary_threshold_m:
            viol_center_045 += 1
        if tick_min_center <= config.psc_narrow_threshold_m:
            viol_center_050 += 1

        # Near-miss: dangerously close or imminent TTC WITHOUT actual physical contact.
        is_contact_tick = t_ns in robot_contact_ticks_ns
        if not is_contact_tick and tick_min_edge > 0.0 and (
            tick_min_edge < config.near_miss_edge_clearance_m
            or (tick_min_ttc is not None and 0.0 < tick_min_ttc < config.near_miss_ttc_s)
        ):
            near_miss_events.append(
                {
                    "time_ns": t_ns,
                    "min_edge_clearance_m": round(tick_min_edge, 6),
                    "min_ttc_s": round(tick_min_ttc, 6) if tick_min_ttc is not None else None,
                }
            )

        # Passage-opening event: after tight clearance, clearance opens significantly.
        if tick_min_edge < config.psc_primary_threshold_m:
            had_tight_pass = True
        elif (
            had_tight_pass
            and prev_min_edge is not None
            and (tick_min_edge - prev_min_edge) >= config.passage_open_clearance_increase_m
        ):
            passage_opening_events.append(
                {
                    "time_ns": t_ns,
                    "edge_clearance_before_m": round(prev_min_edge, 6),
                    "edge_clearance_after_m": round(tick_min_edge, 6),
                }
            )
            had_tight_pass = False
        prev_min_edge = tick_min_edge

    def _pair(viol: int) -> tuple[float, float]:
        vr = viol / n_post
        return (1.0 - vr, vr)

    c_e45, v_e45 = _pair(viol_edge_045)
    c_e50, v_e50 = _pair(viol_edge_050)
    c_c45, v_c45 = _pair(viol_center_045)
    c_c50, v_c50 = _pair(viol_center_050)

    return {
        "has_humans": True,
        "denominator_ticks": n_post,
        "evaluated_pairs": evaluated_pairs,
        "dh_min": {
            "min_center_distance_m": float(min(all_center_d)),
            "min_edge_clearance_m": float(min(all_edge_d)),
            "unit": "m",
            "status": "finite",
            "denominator_pairs": evaluated_pairs,
        },
        "psc": {
            "status": "finite",
            "denominator_ticks": n_post,
            "measured_duration_s": round(n_post * dt_s, 6),
            "primary_threshold_m": config.psc_primary_threshold_m,
            "primary_distance_convention": config.psc_primary_distance_convention,
            "compliance_rate_edge_045": c_e45,
            "violation_rate_edge_045": v_e45,
            "compliance_rate_edge_050": c_e50,
            "violation_rate_edge_050": v_e50,
            "compliance_rate_center_045": c_c45,
            "violation_rate_center_045": v_c45,
            "compliance_rate_center_050": c_c50,
            "violation_rate_center_050": v_c50,
        },
        "ttc": {
            "min_ttc_s": float(min(finite_ttcs)) if finite_ttcs else None,
            "unit": "s",
            "status": "finite" if finite_ttcs else "no_predicted_contact",
            "evaluated_pairs": evaluated_pairs,
            "finite_pair_count": len(finite_ttcs),
        },
        "near_miss_events": near_miss_events,
        "passage_opening_events": passage_opening_events,
    }


def evaluate_p5_episode(
    rows: Sequence[dict[str, Any]],
    events: Sequence[dict[str, Any]],
    *,
    timing: dict[str, int],
    end_reason: str | None,
    infra_valid: bool,
    goals: dict[str, tuple[float, float]],
    radii: dict[str, float],
    protocol: P5ProtocolConfig,
    shortest_feasible_path_m: float | None = None,
    scene_feasibility_status: SceneFeasibilityStatus = "UNSPECIFIED",
    sensor_valid: bool = True,
    schema_provenance_valid: bool = True,
    solver_unobservable: Sequence[str] = ("human_wall", "human_human"),
    last_valid_tick: int | None = None,
    failure_detail: str | None = None,
) -> dict[str, Any]:
    """Full TASK 09.10 P5 episode evaluation with 4-axis outcome/validity separation."""
    dt_ns = int(timing["robot_control_dt_ns"])
    phys_dt_ns = int(timing["physics_dt_ns"])
    dt_s = dt_ns / NS_PER_SECOND

    samples, episodes = contacts_by_kind(events, phys_dt_ns)
    known_kinds = ("robot_wall", "robot_human", "human_wall", "human_human")
    unclassified_samples = sum(v for k, v in samples.items() if k not in known_kinds)

    wc_samples = int(samples["robot_wall"])
    hc_samples = int(samples["robot_human"])
    wc_episodes = int(episodes["robot_wall"])
    hc_episodes = int(episodes["robot_human"])
    robot_contact_ticks_ns = {
        ((int(ev["time_ns"]) + dt_ns - 1) // dt_ns) * dt_ns
        for ev in events
        if ev.get("kind") in ("robot_wall", "robot_human")
    }
    first_robot_contact_ns = min(
        (
            int(ev["time_ns"])
            for ev in events
            if ev.get("kind") in ("robot_wall", "robot_human")
        ),
        default=None,
    )

    clearance = {
        name: distribution(
            row["clearance"][name]
            for row in rows
            if row.get("clearance") is not None and row["clearance"].get(name) is not None
        )
        for name in ("robot_wall_m", "robot_human_m", "human_wall_m", "human_human_m")
    }
    human_overlap = any(
        clearance[name] is not None and clearance[name]["min"] < -1e-4
        for name in ("human_wall_m", "human_human_m")
    )
    robot_overlap = any(
        clearance[name] is not None and clearance[name]["min"] < -1e-4
        for name in ("robot_wall_m", "robot_human_m")
    )
    human_physics_valid: bool | None = (
        False if human_overlap else (True if infra_valid and bool(rows) else None)
    )

    # 1. Determine Data Validity Axis (STRICTLY SEPARATED from policy success/failure!).
    quarantine_reasons: list[str] = []
    if not infra_valid:
        data_validity: DataValidityStatus = "QUARANTINE_INFRA_CRASH"
        quarantine_reasons.append(failure_detail or end_reason or "runtime_infra_failed")
    elif not schema_provenance_valid:
        data_validity = "QUARANTINE_SCHEMA_OR_PROVENANCE_ERROR"
        quarantine_reasons.append("schema_or_provenance_mismatch")
    elif human_overlap or unclassified_samples > 0:
        data_validity = "QUARANTINE_PHYSICS_ANOMALY"
        if human_overlap:
            quarantine_reasons.append("human_geometry_overlap")
        if unclassified_samples > 0:
            quarantine_reasons.append("unclassified_solver_contact")
    elif not sensor_valid:
        data_validity = "QUARANTINE_SENSOR_INVALID"
        quarantine_reasons.append("required_onboard_sensors_invalid")
    else:
        data_validity = "VALID_KEEP_FOR_DATASET"

    eligible_for_dataset = data_validity == "VALID_KEEP_FOR_DATASET"

    # 2. Analyze wait vs deadlock, motion stats, and social/interaction events.
    robot_goal = goals["robot"]
    wait_analysis = analyze_wait_and_deadlock(
        rows, robot_goal_xy=robot_goal, dt_s=dt_s, config=protocol
    )
    motion = _vector_motion_stats(rows, dt_s)
    social = _social_and_interaction_events(
        rows,
        radii=radii,
        dt_s=dt_s,
        config=protocol,
        robot_contact_ticks_ns=robot_contact_ticks_ns,
    )

    # 3. Hard constraints & strict collision-over-goal precedence (T03).
    c_total = wc_episodes + hc_episodes + (1 if unclassified_samples > 0 else 0)
    has_robot_contact = (wc_samples > 0) or (hc_samples > 0) or (c_total > 0)
    final_goal_dist_m = (
        float(dist(rows[-1]["robot"]["xy"], robot_goal)) if rows else None
    )
    within_goal_region = (
        goal_distance_satisfied(
            final_goal_dist_m,
            goal_tolerance_m=protocol.goal_tolerance_m,
            comparison=protocol.goal_comparison,
        )
        if final_goal_dist_m is not None
        else False
    )

    # Safety precedence: ANY robot contact blocks S=1 even if final pose is inside goal region.
    if not infra_valid:
        hard_s: int | None = None
        hard_c: int | None = None
        hard_to: int | None = None
        hard_fp_lit: int | None = None
        hard_fp_eff: int | None = None
        mission_outcome: MissionOutcome = "NOT_EVALUABLE_RUNTIME_FAILED"
        result_label = "INVALID_INFRA"
    elif not sensor_valid:
        hard_s = None
        hard_c = c_total
        hard_to = int(end_reason == "time_budget")
        hard_fp_lit = int(wait_analysis["fp_p5_literal"])
        hard_fp_eff = int(wait_analysis["fp_effective_deadlock"])
        mission_outcome = "NOT_EVALUABLE_SENSOR_INVALID"
        result_label = "INVALID_SENSOR"
    else:
        hard_c = c_total
        hard_to = int(end_reason == "time_budget")
        hard_fp_lit = int(wait_analysis["fp_p5_literal"])
        hard_fp_eff = int(
            wait_analysis["fp_effective_deadlock"]
            or end_reason == "deadlock_freezing"
        )
        goal_safe = (
            (end_reason == "goal_reached" or within_goal_region)
            and not has_robot_contact
            and not robot_overlap
            and not human_overlap
            and hard_to == 0
            and hard_fp_eff == 0
        )
        hard_s = 1 if goal_safe else 0
        if has_robot_contact or robot_overlap or end_reason == "robot_contact":
            mission_outcome = "POLICY_SAFETY_FAILURE"
        elif hard_fp_eff == 1:
            mission_outcome = "POLICY_DEADLOCK_FAILURE"
        elif hard_to == 1:
            mission_outcome = "POLICY_TIMEOUT_FAILURE"
        elif hard_s == 1:
            mission_outcome = "TASK_SUCCESS"
        else:
            mission_outcome = "POLICY_INCOMPLETE"
        result_label = "PASS" if hard_s == 1 else "FAIL"

    # 4. Path efficiency metrics (SPL & PLR) strictly from TASK 09.01 shortest feasible path.
    pl_m = motion["path_length_m"]["value"]
    if shortest_feasible_path_m is None or shortest_feasible_path_m <= 0.0:
        spl_block: dict[str, Any] = {
            "value": None,
            "unit": "ratio",
            "status": "missing_shortest_feasible_path",
            "shortest_feasible_path_m": None,
            "denominator_m": None,
        }
        plr_block: dict[str, Any] = {
            "value": None,
            "unit": "ratio",
            "status": "missing_shortest_feasible_path",
            "formula": protocol.plr_formula,
            "denominator_m": None,
        }
    elif hard_s is None:
        spl_block = {
            "value": None,
            "unit": "ratio",
            "status": "not_evaluable",
            "shortest_feasible_path_m": float(shortest_feasible_path_m),
            "denominator_m": float(max(pl_m, shortest_feasible_path_m)),
        }
        plr_block = {
            "value": None,
            "unit": "ratio",
            "status": "not_evaluable",
            "formula": protocol.plr_formula,
            "denominator_m": float(shortest_feasible_path_m),
        }
    else:
        denom_spl = max(pl_m, float(shortest_feasible_path_m))
        spl_val = float(hard_s) * float(shortest_feasible_path_m) / denom_spl
        spl_block = {
            "value": spl_val,
            "unit": "ratio",
            "status": "finite",
            "shortest_feasible_path_m": float(shortest_feasible_path_m),
            "denominator_m": float(denom_spl),
            "meets_p5_grade_ge_075": spl_val >= protocol.spl_quality_grade_threshold,
        }
        if hard_s == 1:
            plr_block = {
                "value": float(pl_m / float(shortest_feasible_path_m)),
                "unit": "ratio",
                "status": "finite",
                "formula": protocol.plr_formula,
                "denominator_m": float(shortest_feasible_path_m),
            }
        else:
            plr_block = {
                "value": None,
                "unit": "ratio",
                "status": "not_applicable_on_failure",
                "formula": protocol.plr_formula,
                "denominator_m": float(shortest_feasible_path_m),
            }

    # 5. Window eligibility accounting (strictly bounded by terminal / valid prefix; never post-terminal).
    recorded_ticks = max(0, len(rows) - 1)
    valid_prefix_ticks = (
        int(last_valid_tick) if last_valid_tick is not None else recorded_ticks
    )
    valid_prefix_ticks = min(valid_prefix_ticks, recorded_ticks)
    valid_window_eligibility = {
        "eligible_for_production_dataset": eligible_for_dataset,
        "recorded_control_ticks": recorded_ticks,
        "valid_prefix_ticks": valid_prefix_ticks,
        "post_terminal_states_fabricated": False,
        "window_policy_note": (
            "Valid collision/deadlock/timeout episodes keep all causal prefix ticks up to terminal; "
            "quarantined episodes are excluded from clean training shards."
        ),
    }

    psc_primary_key = (
        "compliance_rate_edge_045"
        if protocol.psc_primary_distance_convention == "edge_clearance_m"
        else "compliance_rate_center_045"
    )
    psc_primary_val = social["psc"][psc_primary_key]

    return {
        "schema_version": P5_SCHEMA_VERSION,
        "protocol_id": protocol.profile_id,
        "protocol_sha256": protocol.config_sha256,
        "provisional_pending_researcher_approval": (
            protocol.provisional_pending_researcher_approval
        ),
        "channel": "offline_p5_evaluation_qa_only",
        "inference_input": False,
        # 4 strictly orthogonal axes
        "scene_feasibility_status": scene_feasibility_status,
        "mission_outcome": mission_outcome,
        "data_validity_status": data_validity,
        "quarantine_reasons": quarantine_reasons,
        "valid_window_eligibility": valid_window_eligibility,
        # P5 canonical evaluation_summary block
        "evaluation_summary": {
            "success": hard_s,
            "collisions": hard_c,
            "wall_collisions_wc": wc_episodes,
            "human_collisions_hc": hc_episodes,
            "other_actor_collisions_ac": None,
            "ac_definition_status": protocol.ac_definition_status,
            "timeout": hard_to,
            "deadlock_fp_effective": hard_fp_eff,
            "deadlock_fp_p5_literal": hard_fp_lit,
            "stalled_time_st_s": wait_analysis["observed_stall_s"],
            "stl_value": None,
            "stl_status": protocol.stl_status,
            "path_length_m": pl_m,
            "spl": spl_block["value"],
            "plr": plr_block["value"],
            "personal_space_compliance_psc": psc_primary_val,
            "min_human_edge_clearance_m": social["dh_min"]["min_edge_clearance_m"],
            "min_human_center_distance_m": social["dh_min"]["min_center_distance_m"],
            "min_ttc_s": social["ttc"]["min_ttc_s"],
            "ttc_status": social["ttc"]["status"],
            "average_acceleration_mps2": motion["acceleration_mps2"]["mean"],
            "average_jerk_vector_mps3": motion["jerk_vector_mps3"]["mean"],
            "average_jerk_speed_mps3": motion["jerk_speed_mps3"]["mean"],
            "result": result_label,
        },
        # Detailed provenance, precedence, units & denominators
        "termination": {
            "end_reason": end_reason,
            "goal_tolerance_m": protocol.goal_tolerance_m,
            "goal_comparison": protocol.goal_comparison,
            "final_goal_distance_m": final_goal_dist_m,
            "within_goal_region": within_goal_region,
            "collision_precedence_triggered": bool(has_robot_contact and within_goal_region),
            "first_robot_contact_substep_time_ns": first_robot_contact_ns,
            "simulated_duration_s": round(recorded_ticks * dt_s, 6),
        },
        "contacts": {
            "substep_samples": {
                "robot_wall": wc_samples,
                "robot_human": hc_samples,
                "human_wall": None
                if "human_wall" in solver_unobservable
                else int(samples["human_wall"]),
                "human_human": None
                if "human_human" in solver_unobservable
                else int(samples["human_human"]),
                "unclassified": int(unclassified_samples),
            },
            "episodes": {
                "robot_wall": wc_episodes,
                "robot_human": hc_episodes,
            },
            "clearance_m": clearance,
            "human_physics_valid": human_physics_valid,
            "robot_physical_overlap": robot_overlap,
        },
        "wait_and_deadlock": wait_analysis,
        "quality_metrics": {
            "spl": spl_block,
            "plr": plr_block,
            "motion": motion,
            "social": social,
        },
        "interaction_events": {
            "near_miss_events": social["near_miss_events"],
            "passage_opening_events": social["passage_opening_events"],
            "wait_events": wait_analysis["wait_events"],
            "deadlock_detected": wait_analysis["is_deadlock"],
            "deadlock_type": wait_analysis["deadlock_type"],
        },
    }
