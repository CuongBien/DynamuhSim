"""TASK 09.10 P5 termination & evaluation protocol.

Strictly engine-independent (never imports MuJoCo). Uses GT traces strictly for
post-execution offline evaluation and QA — NEVER as controller or WM inference inputs.

Researcher-approved updates:
1. Goal tolerance — ``epsilon_g = sqrt(L^2 + W^2)`` (circumscribed circle diameter of the
   verified physical Mecanum footprint polygon: ``L = 0.24164 m``, ``W = 0.22700 m`` ->
   ``0.33154018 m``, goal satisfied when ``dist(robot, goal) <= epsilon_g``).
2. Failure & termination cases — Strictly limited to:
   - Human collision (``HC``),
   - Wall / static obstacle collision (``WC`` + ``SC``),
   - Hard Timeout (``time_budget``).
   All other situations continue collecting without stopping. All prior deadlock
   termination rules, deadlock failure outcomes, and deadlock-rate metrics are removed.
3. D14 — ``AC`` replaced by ``SC`` (Static Obstacle Collision): ``C = WC + SC + HC``.
   Fixed nominal reference speed ``v_ref = 0.35 m/s`` with Soft Timeout (``alpha = 2.0``)
   and Hard Timeout (``alpha = 3.0``), distinguishing ``SUCCESS``, ``DELAYED_SUCCESS``,
   and ``TIMEOUT``.
4. D15b — Unified ``PSC`` and ``DH_min`` for non-circular Mecanum robot:
   - ``PSC``: Adapted from SocNavGym (IEEE RO-MAN 2023) for non-circular polygon footprint
     (fraction of timesteps with Euclidean distance from every human center to the rotated
     physical Mecanum polygon footprint ``>= 0.45 m``, in ``[0, 1]``, higher is better).
     Fixed ``0.45 m`` threshold, NOT a PASS/FAIL gate, NOT a termination/quarantine rule,
     and NOT an MPPI hard constraint (Francis et al., ACM THRI 2025, P8 & Guideline M3).
   - ``DH_min``: Minimum center-to-center Euclidean distance between robot and all humans
     across the episode (SocNavGym + Francis et al. ACM THRI 2025, Table I). Physical
     collider clearance is kept separately in ``min_human_edge_clearance_m`` without
     sharing the ``0.45 m`` PSC threshold.
5. D15c metrics (STL, PLR, vector vs speed jerk) are preserved intact pending researcher review.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from hashlib import sha256
from itertools import pairwise
from math import ceil, cos, dist, hypot, isfinite, pi, sin
from pathlib import Path
from statistics import fmean
from typing import Any, Literal

from omegaconf import OmegaConf

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.core.types import NS_PER_SECOND
from narrow_nav.core.validation import positive
from narrow_nav.simulation.world_geometry import WorldCollision, is_static_obstacle_id

from .metrics import contacts_by_kind, distribution, ttc
from .narrow_space_psc import (
    NarrowSpacePSCConfig,
    NarrowSpacePSCEvaluator,
)

P5_SCHEMA_VERSION = 5

# Verified conservative physical XY envelope of sim/mujoco/models/robots/mecanum_robot/robot.xml
# across all 48 mecanum wheel-roller rotation phases (robot_base frame, CCW, metres):
#   chassis_collision: x in [-0.12000, +0.12000], y in [-0.10000, +0.10000]
#   4x mecanum wheels + 48 rollers (swept): x in [-0.12082, +0.12082], y in [-0.11350, +0.11350]
#   lidar & D435i camera mast/housing: fully enclosed inside wheel/chassis XY envelope.
DEFAULT_MECANUM_FOOTPRINT_XY_M: tuple[tuple[float, float], ...] = (
    (0.12082, 0.11350),
    (-0.12082, 0.11350),
    (-0.12082, -0.11350),
    (0.12082, -0.11350),
)
# Circumscribed circle diameter of verified Mecanum footprint:
# L = 0.24164 m, W = 0.22700 m -> epsilon_g = sqrt(L^2 + W^2) = 0.331540177957... m.
DEFAULT_MECANUM_GOAL_TOLERANCE_M: float = hypot(2.0 * 0.12082, 2.0 * 0.11350)
_PSC_BOUNDARY_EPS_M = 1e-12
_PASSAGE_TIGHT_EDGE_CLEARANCE_M = 0.45

SceneFeasibilityStatus = Literal[
    "SPATIALLY_FEASIBLE",
    "TEMPORALLY_FEASIBLE",
    "INFEASIBLE_UNDER_DECLARED_CONSTRAINTS",
    "UNKNOWN",
    "UNSPECIFIED",
]

MissionOutcome = Literal[
    "TASK_SUCCESS",
    "TASK_DELAYED_SUCCESS",
    "POLICY_SAFETY_FAILURE",
    "POLICY_TIMEOUT_FAILURE",
    "POLICY_INCOMPLETE",
    "NOT_EVALUABLE_SENSOR_INVALID",
    "NOT_EVALUABLE_RUNTIME_FAILED",
]

P5OutcomeLabel = Literal[
    "SUCCESS",
    "DELAYED_SUCCESS",
    "TIMEOUT",
    "COLLISION",
    "INCOMPLETE",
    "INVALID_INFRA",
    "INVALID_SENSOR",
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
    goal_tolerance_mode: str
    goal_tolerance_formula: str
    goal_tolerance_m: float
    goal_comparison: Literal["strict_lt", "le"]
    terminate_on_contact: bool
    contact_precedence_over_goal: bool
    timeout_reference_speed_mps: float
    timeout_reference_speed_mode: str
    soft_timeout_factor: float
    hard_timeout_factor: float
    terminate_on_deadlock: bool
    allowed_failure_end_reasons: tuple[str, ...]
    observed_stall_speed_mps: float
    legacy_stall_speed_mps: float
    sc_definition_status: str
    near_miss_edge_clearance_m: float
    near_miss_ttc_s: float
    passage_open_clearance_increase_m: float
    psc_threshold_m: float
    psc_compliance_comparison: Literal["ge"]
    psc_distance_definition: str
    psc_is_pass_fail_gate: bool
    psc_adaptation_note: str
    dh_min_definition: str
    robot_footprint_source: str
    robot_footprint_frame: str
    robot_footprint_polygon_xy_m: tuple[tuple[float, float], ...]
    narrow_space_psc: NarrowSpacePSCConfig
    spl_quality_grade_threshold: float
    plr_formula: str
    average_jerk_source: Literal["jerk_vector_mps3"]


def compute_footprint_circumscribed_diameter_m(
    polygon_local_xy: Sequence[Sequence[float]],
) -> float:
    """Compute goal tolerance ``epsilon_g = sqrt(L^2 + W^2)`` (footprint circumscribed diameter)."""
    poly = validate_convex_footprint_polygon(polygon_local_xy)
    xs = [pt[0] for pt in poly]
    ys = [pt[1] for pt in poly]
    length_m = max(xs) - min(xs)
    width_m = max(ys) - min(ys)
    return float(hypot(length_m, width_m))


def validate_convex_footprint_polygon(
    vertices_xy_m: Sequence[Sequence[float]],
) -> tuple[tuple[float, float], ...]:
    """Validate and normalize a 2D convex robot footprint polygon in CCW order enclosing (0, 0)."""
    pts: list[tuple[float, float]] = []
    for raw in vertices_xy_m:
        if len(raw) != 2:
            raise ConfigurationError("footprint vertices must be 2D [x, y] pairs")
        x, y = float(raw[0]), float(raw[1])
        if not (isfinite(x) and isfinite(y)):
            raise ConfigurationError("footprint vertices must be finite numbers")
        pts.append((x, y))
    if len(pts) >= 2 and hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) <= 1e-12:
        pts.pop()
    if len(pts) < 3:
        raise ConfigurationError("robot footprint polygon requires at least 3 distinct vertices")

    n = len(pts)
    signed_area2 = sum(
        pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1]
        for i in range(n)
    )
    if abs(signed_area2) <= 1e-12:
        raise ConfigurationError("robot footprint polygon must have non-zero area")
    if signed_area2 < 0.0:
        pts.reverse()

    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        x2, y2 = pts[(i + 2) % n]
        cross = (x1 - x0) * (y2 - y1) - (y1 - y0) * (x2 - x1)
        if cross < -1e-9:
            raise ConfigurationError("robot footprint polygon must be convex")

    # Verify robot local origin (0, 0) lies inside or on the boundary of the polygon.
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        origin_cross = (x1 - x0) * (0.0 - y0) - (y1 - y0) * (0.0 - x0)
        if origin_cross < -1e-9:
            raise ConfigurationError("robot footprint polygon must enclose local origin (0, 0)")

    return tuple(pts)


def point_to_convex_polygon_distance_m(
    point_xy: tuple[float, float],
    polygon_local_xy: Sequence[tuple[float, float]],
    *,
    robot_xy: tuple[float, float],
    robot_yaw_rad: float,
) -> float:
    """Exact shortest Euclidean distance from a world point to a posed 2D convex polygon.

    Returns ``0.0`` when the point lies inside or on the boundary of the polygon.
    """
    dx = float(point_xy[0]) - float(robot_xy[0])
    dy = float(point_xy[1]) - float(robot_xy[1])
    c = cos(float(robot_yaw_rad))
    s = sin(float(robot_yaw_rad))
    # Inverse rotation R(-yaw) into robot_base local frame.
    qx = c * dx + s * dy
    qy = -s * dx + c * dy

    n = len(polygon_local_xy)
    inside = True
    best_sq = float("inf")
    for i in range(n):
        x0, y0 = polygon_local_xy[i]
        x1, y1 = polygon_local_xy[(i + 1) % n]
        ex = x1 - x0
        ey = y1 - y0
        if ex * (qy - y0) - ey * (qx - x0) < -1e-12:
            inside = False
        l2 = ex * ex + ey * ey
        if l2 <= 1e-18:
            dsq = (qx - x0) ** 2 + (qy - y0) ** 2
        else:
            t = ((qx - x0) * ex + (qy - y0) * ey) / l2
            if t < 0.0:
                t = 0.0
            elif t > 1.0:
                t = 1.0
            px = x0 + t * ex
            py = y0 + t * ey
            dsq = (qx - px) ** 2 + (qy - py) ** 2
        best_sq = min(best_sq, dsq)

    return 0.0 if inside else float(best_sq**0.5)


def regular_polygon_circle_approximation(
    radius_m: float, *, num_sides: int = 256
) -> tuple[tuple[float, float], ...]:
    """Build a CCW regular polygon approximating a circular footprint of ``radius_m``."""
    r = positive(float(radius_m), "radius_m")
    if num_sides < 8:
        raise ConfigurationError("num_sides must be >= 8 for circle approximation")
    return tuple(
        (r * cos(2.0 * pi * k / num_sides), r * sin(2.0 * pi * k / num_sides))
        for k in range(num_sides)
    )


def socnavgym_circular_psc_compliant(
    human_xy: tuple[float, float],
    robot_xy: tuple[float, float],
    *,
    robot_radius_m: float,
    threshold_m: float = 0.45,
) -> bool:
    """Reference SocNavGym circular PSC compliance test: ``dist_center - r_robot >= threshold``."""
    d_center = hypot(float(human_xy[0]) - float(robot_xy[0]), float(human_xy[1]) - float(robot_xy[1]))
    return (d_center - float(robot_radius_m)) >= (float(threshold_m) - _PSC_BOUNDARY_EPS_M)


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
    sd = data["stall_diagnostics"]
    ce = data["contacts_and_events"]
    qm = data["quality_metrics"]

    goal_cmp = str(term["goal_comparison"])
    if goal_cmp not in ("strict_lt", "le"):
        raise ConfigurationError(f"unsupported goal_comparison {goal_cmp!r}")
    if bool(term.get("terminate_on_deadlock", False)):
        raise ConfigurationError(
            "deadlock termination is forbidden: only collision (HC, WC/SC) and timeout may fail/stop an episode"
        )
    psc_cmp = str(qm["psc_compliance_comparison"])
    if psc_cmp != "ge":
        raise ConfigurationError(
            f"D15b requires psc_compliance_comparison='ge' (>= 0.45 m), got {psc_cmp!r}"
        )
    if bool(qm["psc_is_pass_fail_gate"]):
        raise ConfigurationError(
            "D15b forbids using PSC as a PASS/FAIL gate (psc_is_pass_fail_gate must be false)"
        )
    footprint_poly = validate_convex_footprint_polygon(qm["robot_footprint_polygon_xy_m"])
    goal_tol_mode = str(term["goal_tolerance_mode"])
    goal_tol_formula = str(term["goal_tolerance_formula"])
    goal_tol_m = positive(float(term["goal_tolerance_m"]), "goal_tolerance_m")
    if goal_tol_mode == "footprint_circumscribed_diameter":
        expected_diam = compute_footprint_circumscribed_diameter_m(footprint_poly)
        if abs(goal_tol_m - expected_diam) > 1e-5:
            raise ConfigurationError(
                f"goal_tolerance_m={goal_tol_m} does not match footprint circumscribed diameter "
                f"sqrt(L^2 + W^2)={expected_diam:.8f} m"
            )
    soft_f = positive(float(term["soft_timeout_factor"]), "soft_timeout_factor")
    hard_f = positive(float(term["hard_timeout_factor"]), "hard_timeout_factor")
    if hard_f < soft_f:
        raise ConfigurationError("hard_timeout_factor must be >= soft_timeout_factor")
    allowed_failures = tuple(str(r) for r in term["allowed_failure_end_reasons"])
    if set(allowed_failures) != {"robot_contact", "time_budget"}:
        raise ConfigurationError(
            "allowed_failure_end_reasons must be exactly ['robot_contact', 'time_budget']"
        )
    ns_raw = qm.get("narrow_space_psc") or {}
    narrow_space_psc_cfg = NarrowSpacePSCConfig(
        sigma_0_m=float(ns_raw.get("sigma_0_m", 0.80)),
        k_vel_s_per_m=float(ns_raw.get("k_vel_s_per_m", 0.50)),
        side_ratio=float(ns_raw.get("side_ratio", 2.0 / 3.0)),
        rear_ratio=float(ns_raw.get("rear_ratio", 0.50)),
        tau_ps=float(ns_raw.get("tau_ps", 0.50)),
        d_intimate_m=float(ns_raw.get("d_intimate_m", 0.25)),
        r_classic_m=float(ns_raw.get("r_classic_m", 1.20)),
        v_stop_mps=float(ns_raw.get("v_stop_mps", 0.05)),
        human_heading_min_speed_mps=float(
            ns_raw.get("human_heading_min_speed_mps", 0.05)
        ),
        open_space_wall_clearance_m=float(
            ns_raw.get("open_space_wall_clearance_m", 5.0)
        ),
    )

    jerk_source = qm.get("average_jerk_source", "jerk_vector_mps3")
    if jerk_source != "jerk_vector_mps3":
        raise ConfigurationError("P5 average_jerk_source must be jerk_vector_mps3")
    return P5ProtocolConfig(
        profile_id=str(data["profile_id"]),
        config_sha256=digest,
        provisional_pending_researcher_approval=bool(
            data["provisional_pending_researcher_approval"]
        ),
        goal_tolerance_mode=goal_tol_mode,
        goal_tolerance_formula=goal_tol_formula,
        goal_tolerance_m=goal_tol_m,
        goal_comparison=goal_cmp,  # type: ignore[arg-type]
        terminate_on_contact=bool(term["terminate_on_contact"]),
        contact_precedence_over_goal=bool(term["contact_precedence_over_goal"]),
        timeout_reference_speed_mps=positive(
            float(term["timeout_reference_speed_mps"]), "timeout_reference_speed_mps"
        ),
        timeout_reference_speed_mode=str(term["timeout_reference_speed_mode"]),
        soft_timeout_factor=soft_f,
        hard_timeout_factor=hard_f,
        terminate_on_deadlock=False,
        allowed_failure_end_reasons=allowed_failures,
        observed_stall_speed_mps=positive(
            float(sd["observed_stall_speed_mps"]), "observed_stall_speed_mps"
        ),
        legacy_stall_speed_mps=positive(
            float(sd["legacy_stall_speed_mps"]), "legacy_stall_speed_mps"
        ),
        sc_definition_status=str(ce["sc_definition_status"]),
        near_miss_edge_clearance_m=positive(
            float(ce["near_miss_edge_clearance_m"]), "near_miss_edge_clearance_m"
        ),
        near_miss_ttc_s=positive(float(ce["near_miss_ttc_s"]), "near_miss_ttc_s"),
        passage_open_clearance_increase_m=positive(
            float(ce["passage_open_clearance_increase_m"]),
            "passage_open_clearance_increase_m",
        ),
        psc_threshold_m=positive(float(qm["psc_threshold_m"]), "psc_threshold_m"),
        psc_compliance_comparison="ge",
        psc_distance_definition=str(qm["psc_distance_definition"]),
        psc_is_pass_fail_gate=bool(qm["psc_is_pass_fail_gate"]),
        psc_adaptation_note=str(qm["psc_adaptation_note"]),
        dh_min_definition=str(qm["dh_min_definition"]),
        robot_footprint_source=str(qm["robot_footprint_source"]),
        robot_footprint_frame=str(qm["robot_footprint_frame"]),
        robot_footprint_polygon_xy_m=footprint_poly,
        narrow_space_psc=narrow_space_psc_cfg,
        spl_quality_grade_threshold=positive(
            float(qm["spl_quality_grade_threshold"]), "spl_quality_grade_threshold"
        ),
        plr_formula=str(qm["plr_formula"]),
        average_jerk_source=jerk_source,
    )


def compute_p5_timeout_budget_ns(
    shortest_feasible_path_m: float,
    *,
    reference_speed_mps: float = 0.35,
    timeout_factor: float = 2.0,
    control_dt_ns: int = 50_000_000,
) -> tuple[int, int]:
    """Compute one P5 timeout budget ``T = ceil_to_tick(S_path / v_ref * alpha)``."""
    s_path = positive(float(shortest_feasible_path_m), "shortest_feasible_path_m")
    v_ref = positive(float(reference_speed_mps), "reference_speed_mps")
    factor = positive(float(timeout_factor), "timeout_factor")
    if control_dt_ns <= 0:
        raise ConfigurationError("control_dt_ns must be positive")
    raw_seconds = (s_path / v_ref) * factor
    max_ticks = max(1, ceil((raw_seconds * NS_PER_SECOND - 1e-6) / control_dt_ns))
    return max_ticks * control_dt_ns, max_ticks


def compute_p5_timeout_budgets_ns(
    shortest_feasible_path_m: float,
    *,
    reference_speed_mps: float = 0.35,
    soft_timeout_factor: float = 2.0,
    hard_timeout_factor: float = 3.0,
    control_dt_ns: int = 50_000_000,
) -> dict[str, Any]:
    """Compute D14 Soft (alpha=2.0) and Hard (alpha=3.0) timeout budgets from fixed v_ref."""
    if hard_timeout_factor < soft_timeout_factor:
        raise ConfigurationError("hard_timeout_factor must be >= soft_timeout_factor")
    soft_ns, soft_ticks = compute_p5_timeout_budget_ns(
        shortest_feasible_path_m,
        reference_speed_mps=reference_speed_mps,
        timeout_factor=soft_timeout_factor,
        control_dt_ns=control_dt_ns,
    )
    hard_ns, hard_ticks = compute_p5_timeout_budget_ns(
        shortest_feasible_path_m,
        reference_speed_mps=reference_speed_mps,
        timeout_factor=hard_timeout_factor,
        control_dt_ns=control_dt_ns,
    )
    return {
        "shortest_feasible_path_m": float(shortest_feasible_path_m),
        "reference_speed_mps": float(reference_speed_mps),
        "soft_timeout_factor": float(soft_timeout_factor),
        "hard_timeout_factor": float(hard_timeout_factor),
        "soft_duration_ns": soft_ns,
        "soft_max_ticks": soft_ticks,
        "hard_duration_ns": hard_ns,
        "hard_max_ticks": hard_ticks,
    }


def goal_distance_satisfied(
    distance_m: float,
    *,
    goal_tolerance_m: float,
    comparison: Literal["strict_lt", "le"] = "le",
) -> bool:
    """Check goal arrival within ``epsilon_g = sqrt(L^2 + W^2)`` (``<=`` by default)."""
    return (
        distance_m < goal_tolerance_m
        if comparison == "strict_lt"
        else distance_m <= goal_tolerance_m
    )


def _compute_stall_diagnostics(
    rows: Sequence[dict[str, Any]],
    *,
    dt_s: float,
    config: P5ProtocolConfig,
) -> dict[str, Any]:
    """Compute purely kinematic low-speed duration statistics (ST).

    NEVER terminates an episode and NEVER classifies deadlock or failure.
    """
    if len(rows) <= 1:
        return {
            "observed_stall_s": 0.0,
            "observed_stall_legacy_v002_s": 0.0,
            "longest_low_speed_streak_s": 0.0,
            "measured_duration_s": 0.0,
        }

    observed_stall_ticks = 0
    legacy_stall_ticks = 0
    low_speed_streak = 0
    longest_low_speed = 0

    for row in rows[1:]:
        rvx, rvy = float(row["robot"]["velocity"][0]), float(row["robot"]["velocity"][1])
        spd = hypot(rvx, rvy)
        if spd < config.legacy_stall_speed_mps:
            legacy_stall_ticks += 1
        if spd < config.observed_stall_speed_mps:
            observed_stall_ticks += 1
            low_speed_streak += 1
            longest_low_speed = max(longest_low_speed, low_speed_streak)
        else:
            low_speed_streak = 0

    return {
        "observed_stall_s": round(observed_stall_ticks * dt_s, 6),
        "observed_stall_legacy_v002_s": round(legacy_stall_ticks * dt_s, 6),
        "longest_low_speed_streak_s": round(longest_low_speed * dt_s, 6),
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
    robot_footprint_xy_m: Sequence[Sequence[float]] | None = None,
) -> dict[str, Any]:
    """Compute unified D15b PSC (polygon footprint >= 0.45 m), DH_min (center-to-center),
    separate physical edge clearance, TTC, raw distance series & near-miss/passage events.
    """
    footprint_poly = (
        validate_convex_footprint_polygon(robot_footprint_xy_m)
        if robot_footprint_xy_m is not None
        else config.robot_footprint_polygon_xy_m
    )
    footprint_source = (
        "caller_override_polygon"
        if robot_footprint_xy_m is not None
        else config.robot_footprint_source
    )
    eval_hz = round(1.0 / dt_s, 6) if dt_s > 0.0 else None

    n_post = max(0, len(rows) - 1)
    has_humans = bool(rows) and bool(rows[0]["humans"])
    if not has_humans or n_post == 0:
        status = "no_humans_in_scene" if not has_humans else "unavailable"
        return {
            "has_humans": has_humans,
            "denominator_ticks": n_post,
            "evaluation_frequency_hz": eval_hz,
            "evaluated_pairs": 0,
            "dh_min": {
                "value_m": None,
                "min_center_distance_m": None,
                "min_edge_clearance_m": None,
                "min_footprint_distance_m": None,
                "definition_id": "center_to_center_euclidean_min_socnavgym_thri2025_v1",
                "definition": config.dh_min_definition,
                "unit": "m",
                "status": status,
                "denominator_pairs": 0,
                "edge_clearance_note": (
                    "Physical collider edge clearance is tracked separately from DH_min "
                    "and does NOT share the 0.45 m PSC threshold."
                ),
            },
            "psc": {
                "value": None,
                "status": status,
                "compliant_ticks": 0,
                "violating_ticks": 0,
                "denominator_ticks": n_post,
                "evaluation_frequency_hz": eval_hz,
                "measured_duration_s": round(n_post * dt_s, 6),
                "threshold_m": config.psc_threshold_m,
                "compliance_comparison": config.psc_compliance_comparison,
                "compliance_condition": (
                    f"min_human_center_to_robot_footprint_distance_m >= {config.psc_threshold_m:.2f}"
                ),
                "higher_is_better": True,
                "value_range": [0.0, 1.0],
                "is_pass_fail_gate": config.psc_is_pass_fail_gate,
                "definition_id": "socnavgym_adapted_noncircular_polygon_psc_v1",
                "distance_definition": config.psc_distance_definition,
                "adaptation_note": config.psc_adaptation_note,
                "robot_footprint_source": footprint_source,
                "robot_footprint_frame": config.robot_footprint_frame,
                "robot_footprint_polygon_xy_m": [[x, y] for x, y in footprint_poly],
            },
            "raw_distances": {
                "unit": "m",
                "per_tick_time_ns": [],
                "per_tick_min_footprint_distance_m": [],
                "per_tick_min_center_distance_m": [],
                "per_tick_min_edge_clearance_m": [],
                "footprint_distance_summary_m": None,
                "center_distance_summary_m": None,
                "edge_clearance_summary_m": None,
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
    all_footprint_d: list[float] = []
    per_tick_time_ns: list[int] = []
    per_tick_min_footprint_d: list[float] = []
    per_tick_min_center_d: list[float] = []
    per_tick_min_edge_d: list[float] = []
    finite_ttcs: list[float] = []
    evaluated_pairs = 0

    compliant_ticks = 0
    violating_ticks = 0

    near_miss_events: list[dict[str, Any]] = []
    passage_opening_events: list[dict[str, Any]] = []
    prev_min_edge: float | None = None
    had_tight_pass = False

    for row in rows[1:]:
        t_ns = int(row["time_ns"])
        rx, ry = float(row["robot"]["xy"][0]), float(row["robot"]["xy"][1])
        ryaw = float(row["robot"].get("yaw", 0.0))
        rvx, rvy = float(row["robot"]["velocity"][0]), float(row["robot"]["velocity"][1])

        tick_min_center = float("inf")
        tick_min_edge = float("inf")
        tick_min_footprint = float("inf")
        tick_min_ttc: float | None = None

        for pid, human in row["humans"].items():
            hx, hy = float(human["xy"][0]), float(human["xy"][1])
            hvx, hvy = float(human["velocity"][0]), float(human["velocity"][1])
            rel = (hx - rx, hy - ry)
            vel = (hvx - rvx, hvy - rvy)
            r_sum = r_robot + float(radii[pid])
            d_c = hypot(*rel)
            d_e = d_c - r_sum
            d_fp = point_to_convex_polygon_distance_m(
                (hx, hy),
                footprint_poly,
                robot_xy=(rx, ry),
                robot_yaw_rad=ryaw,
            )
            evaluated_pairs += 1
            all_center_d.append(d_c)
            all_edge_d.append(d_e)
            all_footprint_d.append(d_fp)
            tick_min_center = min(tick_min_center, d_c)
            tick_min_edge = min(tick_min_edge, d_e)
            tick_min_footprint = min(tick_min_footprint, d_fp)
            h_ttc = ttc(rel, vel, r_sum)
            if h_ttc is not None:
                finite_ttcs.append(h_ttc)
                tick_min_ttc = h_ttc if tick_min_ttc is None else min(tick_min_ttc, h_ttc)

        per_tick_time_ns.append(t_ns)
        per_tick_min_footprint_d.append(tick_min_footprint)
        per_tick_min_center_d.append(tick_min_center)
        per_tick_min_edge_d.append(tick_min_edge)

        if tick_min_footprint >= config.psc_threshold_m - _PSC_BOUNDARY_EPS_M:
            compliant_ticks += 1
        else:
            violating_ticks += 1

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

        if tick_min_edge < _PASSAGE_TIGHT_EDGE_CLEARANCE_M:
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

    psc_value = compliant_ticks / n_post
    min_center_m = float(min(all_center_d))
    min_edge_m = float(min(all_edge_d))
    min_footprint_m = float(min(all_footprint_d))

    return {
        "has_humans": True,
        "denominator_ticks": n_post,
        "evaluation_frequency_hz": eval_hz,
        "evaluated_pairs": evaluated_pairs,
        "dh_min": {
            "value_m": min_center_m,
            "min_center_distance_m": min_center_m,
            "min_edge_clearance_m": min_edge_m,
            "min_footprint_distance_m": min_footprint_m,
            "definition_id": "center_to_center_euclidean_min_socnavgym_thri2025_v1",
            "definition": config.dh_min_definition,
            "unit": "m",
            "status": "finite",
            "denominator_pairs": evaluated_pairs,
            "edge_clearance_note": (
                "Physical collider edge clearance is tracked separately from DH_min "
                "and does NOT share the 0.45 m PSC threshold."
            ),
        },
        "psc": {
            "value": psc_value,
            "status": "finite",
            "compliant_ticks": compliant_ticks,
            "violating_ticks": violating_ticks,
            "denominator_ticks": n_post,
            "evaluation_frequency_hz": eval_hz,
            "measured_duration_s": round(n_post * dt_s, 6),
            "threshold_m": config.psc_threshold_m,
            "compliance_comparison": config.psc_compliance_comparison,
            "compliance_condition": (
                f"min_human_center_to_robot_footprint_distance_m >= {config.psc_threshold_m:.2f}"
            ),
            "higher_is_better": True,
            "value_range": [0.0, 1.0],
            "is_pass_fail_gate": config.psc_is_pass_fail_gate,
            "definition_id": "socnavgym_adapted_noncircular_polygon_psc_v1",
            "distance_definition": config.psc_distance_definition,
            "adaptation_note": config.psc_adaptation_note,
            "robot_footprint_source": footprint_source,
            "robot_footprint_frame": config.robot_footprint_frame,
            "robot_footprint_polygon_xy_m": [[x, y] for x, y in footprint_poly],
        },
        "raw_distances": {
            "unit": "m",
            "per_tick_time_ns": per_tick_time_ns,
            "per_tick_min_footprint_distance_m": per_tick_min_footprint_d,
            "per_tick_min_center_distance_m": per_tick_min_center_d,
            "per_tick_min_edge_clearance_m": per_tick_min_edge_d,
            "footprint_distance_summary_m": distribution(per_tick_min_footprint_d),
            "center_distance_summary_m": distribution(per_tick_min_center_d),
            "edge_clearance_summary_m": distribution(per_tick_min_edge_d),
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


def _reclassify_static_obstacle_events(
    events: Sequence[dict[str, Any]], *, robot_id: str = "robot"
) -> list[dict[str, Any]]:
    """Split ``robot_wall`` events into ``robot_wall`` (WC) vs ``robot_static_obstacle`` (SC)."""
    out: list[dict[str, Any]] = []
    for ev in events:
        kind = ev.get("kind")
        if kind == "robot_wall":
            first_id = str(ev.get("first_id", ""))
            second_id = str(ev.get("second_id", ""))
            other_id = second_id if first_id == robot_id else first_id
            if is_static_obstacle_id(other_id):
                out.append({**ev, "kind": "robot_static_obstacle"})
                continue
        out.append(ev)
    return out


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
    collision: WorldCollision | None = None,
    soft_timeout_ns: int | None = None,
    hard_timeout_ns: int | None = None,
    robot_footprint_xy_m: Sequence[Sequence[float]] | None = None,
    scenario_context: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Full TASK 09.10 P5 episode evaluation (collision HC/WC/SC, Soft/Hard Timeout, D15b PSC/DH_min, Kirby+Vega narrow-space PSC)."""
    dt_ns = int(timing["robot_control_dt_ns"])
    phys_dt_ns = int(timing["physics_dt_ns"])
    dt_s = dt_ns / NS_PER_SECOND

    # Split static contacts into WC (robot_wall) and SC (robot_static_obstacle) per D14.
    classified_events = _reclassify_static_obstacle_events(events)
    samples, episodes = contacts_by_kind(classified_events, phys_dt_ns)
    known_kinds = (
        "robot_wall",
        "robot_static_obstacle",
        "robot_human",
        "human_wall",
        "human_human",
    )
    unclassified_samples = sum(v for k, v in samples.items() if k not in known_kinds)

    wc_samples = int(samples["robot_wall"])
    sc_samples = int(samples["robot_static_obstacle"])
    hc_samples = int(samples["robot_human"])
    wc_episodes = int(episodes["robot_wall"])
    sc_episodes = int(episodes["robot_static_obstacle"])
    hc_episodes = int(episodes["robot_human"])

    robot_contact_kinds = ("robot_wall", "robot_static_obstacle", "robot_human")
    robot_contact_ticks_ns = {
        ((int(ev["time_ns"]) + dt_ns - 1) // dt_ns) * dt_ns
        for ev in classified_events
        if ev.get("kind") in robot_contact_kinds
    }
    first_robot_contact_ns = min(
        (
            int(ev["time_ns"])
            for ev in classified_events
            if ev.get("kind") in robot_contact_kinds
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

    # 1. Data Validity Axis (STRICTLY SEPARATED from policy success/failure).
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

    # 2. Compute Soft (alpha=2.0) and Hard (alpha=3.0) timeout budgets from fixed v_ref.
    eff_soft_ns = soft_timeout_ns
    eff_hard_ns = hard_timeout_ns
    if shortest_feasible_path_m is not None and shortest_feasible_path_m > 0.0:
        budgets = compute_p5_timeout_budgets_ns(
            shortest_feasible_path_m,
            reference_speed_mps=protocol.timeout_reference_speed_mps,
            soft_timeout_factor=protocol.soft_timeout_factor,
            hard_timeout_factor=protocol.hard_timeout_factor,
            control_dt_ns=dt_ns,
        )
        if eff_soft_ns is None:
            eff_soft_ns = budgets["soft_duration_ns"]
        if eff_hard_ns is None:
            eff_hard_ns = budgets["hard_duration_ns"]
    else:
        budgets = None

    recorded_ticks = max(0, len(rows) - 1)
    simulated_duration_ns = int(rows[-1]["time_ns"]) if rows else 0

    # 3. Pre-check safe goal arrival (collision ALWAYS takes precedence over goal).
    c_total = wc_episodes + sc_episodes + hc_episodes + (1 if unclassified_samples > 0 else 0)
    has_robot_contact = (
        (wc_samples > 0) or (sc_samples > 0) or (hc_samples > 0) or (c_total > 0)
    )
    robot_goal = goals["robot"]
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
    hard_timeout_hit = bool(
        end_reason == "time_budget"
        or (eff_hard_ns is not None and simulated_duration_ns > eff_hard_ns)
    )
    resolved_goal_safely = bool(
        infra_valid
        and sensor_valid
        and (end_reason == "goal_reached" or within_goal_region)
        and not has_robot_contact
        and not robot_overlap
        and not human_overlap
        and not hard_timeout_hit
    )

    # 4. Run kinematic stall stats, motion stats, D15b social metrics, and Kirby+Vega narrow-space PSC.
    stall_stats = _compute_stall_diagnostics(rows, dt_s=dt_s, config=protocol)
    motion = _vector_motion_stats(rows, dt_s)
    social = _social_and_interaction_events(
        rows,
        radii=radii,
        dt_s=dt_s,
        config=protocol,
        robot_contact_ticks_ns=robot_contact_ticks_ns,
        robot_footprint_xy_m=robot_footprint_xy_m,
    )
    ns_evaluator = NarrowSpacePSCEvaluator(
        collision=collision,
        robot_radius_m=float(radii.get("robot", 0.18)),
        human_radius_m=float(
            next(
                (val for key, val in radii.items() if key != "robot"),
                0.25,
            )
        ),
        dt_s=dt_s,
        config=protocol.narrow_space_psc,
    )
    for row in rows[1:]:
        ns_evaluator.step(
            row["robot"]["xy"],
            row["robot"]["velocity"],
            row["humans"],
            radii=radii,
        )
    narrow_space_psc = ns_evaluator.summarize()
    social["narrow_space_psc"] = narrow_space_psc

    # 5. Outcome classification: ONLY collision (HC, WC/SC) and Hard Timeout count as failure cases.
    soft_timeout_exceeded = bool(
        eff_soft_ns is not None and simulated_duration_ns > eff_soft_ns
    )
    if not infra_valid:
        hard_s: int | None = None
        standard_s: int | None = None
        delayed_s: int | None = None
        hard_c: int | None = None
        hard_to: int | None = None
        mission_outcome: MissionOutcome = "NOT_EVALUABLE_RUNTIME_FAILED"
        p5_outcome_label: P5OutcomeLabel = "INVALID_INFRA"
        timeout_tier = "invalid_infra"
        result_label = "INVALID_INFRA"
    elif not sensor_valid:
        hard_s = None
        standard_s = None
        delayed_s = None
        hard_c = c_total
        hard_to = int(hard_timeout_hit)
        mission_outcome = "NOT_EVALUABLE_SENSOR_INVALID"
        p5_outcome_label = "INVALID_SENSOR"
        timeout_tier = "invalid_sensor"
        result_label = "INVALID_SENSOR"
    else:
        hard_c = c_total
        hard_to = int(hard_timeout_hit)
        goal_safe = resolved_goal_safely
        hard_s = 1 if goal_safe else 0
        if has_robot_contact or robot_overlap or end_reason == "robot_contact":
            standard_s = 0
            delayed_s = 0
            mission_outcome = "POLICY_SAFETY_FAILURE"
            p5_outcome_label = "COLLISION"
            timeout_tier = "terminated_by_collision"
            result_label = "FAIL"
        elif hard_to == 1:
            standard_s = 0
            delayed_s = 0
            mission_outcome = "POLICY_TIMEOUT_FAILURE"
            p5_outcome_label = "TIMEOUT"
            timeout_tier = "hard_timeout"
            result_label = "FAIL"
        elif goal_safe:
            if soft_timeout_exceeded:
                standard_s = 0
                delayed_s = 1
                mission_outcome = "TASK_DELAYED_SUCCESS"
                p5_outcome_label = "DELAYED_SUCCESS"
                timeout_tier = "delayed_within_hard_timeout"
                result_label = "DELAYED_SUCCESS"
            else:
                standard_s = 1
                delayed_s = 0
                mission_outcome = "TASK_SUCCESS"
                p5_outcome_label = "SUCCESS"
                timeout_tier = "within_soft_timeout"
                result_label = "PASS"
        else:
            standard_s = 0
            delayed_s = 0
            mission_outcome = "POLICY_INCOMPLETE"
            p5_outcome_label = "INCOMPLETE"
            timeout_tier = "incomplete"
            result_label = "FAIL"

    # 6. Path efficiency metrics (SPL & PLR) strictly from TASK 09.01 shortest feasible path.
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
            raw_ratio = pl_m / float(shortest_feasible_path_m)
            # The configured arrival region allows terminal before reaching the goal centre.
            plr_block = {
                "value": max(1.0, raw_ratio),
                "raw_path_ratio": raw_ratio,
                "goal_region_floor_applied": raw_ratio < 1.0,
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

    # 7. Window eligibility accounting (strictly bounded by terminal / valid prefix).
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
            "Valid collision/timeout episodes keep all causal prefix ticks up to terminal; "
            "quarantined episodes are excluded from clean training shards."
        ),
    }

    psc_value = social["psc"]["value"]

    return {
        "schema_version": P5_SCHEMA_VERSION,
        "protocol_id": protocol.profile_id,
        "protocol_sha256": protocol.config_sha256,
        "provisional_pending_researcher_approval": (
            protocol.provisional_pending_researcher_approval
        ),
        "channel": "offline_p5_evaluation_qa_only",
        "inference_input": False,
        "scenario_context": dict(scenario_context) if scenario_context is not None else {},
        # 4 strictly orthogonal axes (PSC is NEVER a termination, PASS/FAIL, or quarantine gate)
        "scene_feasibility_status": scene_feasibility_status,
        "mission_outcome": mission_outcome,
        "p5_outcome_label": p5_outcome_label,
        "data_validity_status": data_validity,
        "quarantine_reasons": quarantine_reasons,
        "valid_window_eligibility": valid_window_eligibility,
        # P5 canonical evaluation_summary block (only HC, WC/SC, TIMEOUT count as failed)
        "evaluation_summary": {
            "success": hard_s,
            "standard_success": standard_s,
            "delayed_success": delayed_s,
            "collisions": hard_c,
            "wall_collisions_wc": wc_episodes,
            "static_obstacle_collisions_sc": sc_episodes,
            "sc_definition_status": protocol.sc_definition_status,
            "human_collisions_hc": hc_episodes,
            "timeout": hard_to,
            "soft_timeout_exceeded": int(soft_timeout_exceeded) if hard_s is not None else None,
            "stalled_time_st_s": stall_stats["observed_stall_s"],
            "path_length_m": pl_m,
            "spl": spl_block["value"],
            "plr": plr_block["value"],
            "personal_space_compliance_psc": psc_value,
            "intimate_space_compliance_isc": narrow_space_psc["ISC"],
            "psc_adapt": narrow_space_psc["PSC_adapt"],
            "psc_active": narrow_space_psc["PSC_active"],
            "psc_classic_1_2m": narrow_space_psc["PSC_classic_1.2m"],
            "pii_s": narrow_space_psc["PII_sec"],
            "min_surf_dist_m": narrow_space_psc["Min_Surf_Dist_m"],
            "passing_speed_mps": narrow_space_psc["Passing_Speed_mps"],
            "dh_min_m": social["dh_min"]["value_m"],
            "min_human_center_distance_m": social["dh_min"]["min_center_distance_m"],
            "min_human_edge_clearance_m": social["dh_min"]["min_edge_clearance_m"],
            "min_human_footprint_distance_m": social["dh_min"]["min_footprint_distance_m"],
            "min_ttc_s": social["ttc"]["min_ttc_s"],
            "ttc_status": social["ttc"]["status"],
            "average_acceleration_mps2": motion["acceleration_mps2"]["mean"],
            "average_jerk_mps3": motion[protocol.average_jerk_source]["mean"],
            "average_jerk_vector_mps3": motion["jerk_vector_mps3"]["mean"],
            "average_jerk_speed_mps3": motion["jerk_speed_mps3"]["mean"],
            "outcome_label": p5_outcome_label,
            "result": result_label,
        },
        # Detailed provenance, precedence, Soft/Hard timeouts, units & denominators
        "termination": {
            "end_reason": end_reason,
            "goal_tolerance_mode": protocol.goal_tolerance_mode,
            "goal_tolerance_formula": protocol.goal_tolerance_formula,
            "goal_tolerance_m": protocol.goal_tolerance_m,
            "goal_comparison": protocol.goal_comparison,
            "final_goal_distance_m": final_goal_dist_m,
            "within_goal_region": within_goal_region,
            "collision_precedence_triggered": bool(has_robot_contact and within_goal_region),
            "first_robot_contact_substep_time_ns": first_robot_contact_ns,
            "simulated_duration_ns": simulated_duration_ns,
            "simulated_duration_s": round(recorded_ticks * dt_s, 6),
            "timeout_reference_speed_mps": protocol.timeout_reference_speed_mps,
            "timeout_reference_speed_mode": protocol.timeout_reference_speed_mode,
            "soft_timeout_factor": protocol.soft_timeout_factor,
            "hard_timeout_factor": protocol.hard_timeout_factor,
            "soft_timeout_ns": eff_soft_ns,
            "hard_timeout_ns": eff_hard_ns,
            "soft_timeout_s": round(eff_soft_ns / NS_PER_SECOND, 6) if eff_soft_ns is not None else None,
            "hard_timeout_s": round(eff_hard_ns / NS_PER_SECOND, 6) if eff_hard_ns is not None else None,
            "timeout_tier": timeout_tier,
            "timeout_budgets": budgets,
            "allowed_failure_end_reasons": list(protocol.allowed_failure_end_reasons),
        },
        "contacts": {
            "substep_samples": {
                "robot_wall": wc_samples,
                "robot_static_obstacle": sc_samples,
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
                "robot_static_obstacle": sc_episodes,
                "robot_human": hc_episodes,
            },
            "clearance_m": clearance,
            "human_physics_valid": human_physics_valid,
            "robot_physical_overlap": robot_overlap,
        },
        "stall_diagnostics": stall_stats,
        "quality_metrics": {
            "spl": spl_block,
            "plr": plr_block,
            "motion": motion,
            "social": social,
        },
        "interaction_events": {
            "near_miss_events": social["near_miss_events"],
            "passage_opening_events": social["passage_opening_events"],
        },
    }
