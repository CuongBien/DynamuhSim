"""D-ENV shared quantities and the corridor head-count rule (researcher decision 2026-12-06).

E0: every quantity comes from a profile or config, never from a literal in this module.

* ``hw(c)``: walk half-width of character ``c`` from the D13 profile envelope
  (``half_extent_by_character_m[c].walk``); the k-th human of a case renders as
  ``character_assignment.cycle[k mod len]``.
* ``d_robot = 2 x`` the robot bounding-disc radius (``configs/robots/<robot>.yaml``).
* ``m = planning_margin_m`` of the P1 profile.
* ``W_multi_min = sum(2 hw(c) for the humans sharing one cross-section at one time)
  + d_robot + (entities + 1) m``, entities = those humans + the robot.
* Valid witness actions: the MPPI baseline motion limits (no reversing).

E1: below ``W_multi_min`` a corridor case keeps exactly one moving human; MG exists only where
the rule allows several humans; counter-flow lanes keep ``hw(a) + hw(b) + m`` apart.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from narrow_nav.core.errors import ConfigurationError

ROBOT_CONFIG = "configs/robots/mecanum_robot.yaml"
MPPI_CONFIG = "configs/navigation/mppi_baseline_v1.yaml"
P5_PROTOCOL = "configs/evaluation/p5_protocol_v1.yaml"
# Nominal human tracks and the witness search share the dataset 10 Hz grid.
TRACK_DT_S = 0.1


@dataclass(frozen=True, slots=True)
class RobotActionLimits:
    """Robot actions a witness may use: exactly the set the dataset generates (no reverse)."""

    radius_m: float
    min_vx_mps: float
    max_vx_mps: float
    max_vy_mps: float
    max_speed_mps: float
    max_omega_radps: float
    max_accel_mps2: float
    max_alpha_radps2: float


@dataclass(frozen=True, slots=True)
class EnvQuantities:
    hw_by_character_m: Mapping[str, float]
    character_cycle: tuple[str, ...]
    d_robot_m: float
    planning_margin_m: float
    limits: RobotActionLimits
    soft_timeout_factor: float
    timeout_reference_speed_mps: float
    goal_tolerance_m: float

    def character(self, roster_index: int) -> str:
        return self.character_cycle[roster_index % len(self.character_cycle)]

    def hw_by_human(self, human_ids: Sequence[str]) -> dict[str, float]:
        """Walk half-width of each human, in roster order (human_01 is index 0)."""
        return {
            human: float(self.hw_by_character_m[self.character(index)])
            for index, human in enumerate(human_ids)
        }

    def w_multi_min(self, hws: Sequence[float]) -> float:
        """Width for ``len(hws)`` humans and the robot side by side, each gap ``>= m``."""
        if not hws:
            return self.d_robot_m + 2 * self.planning_margin_m
        return sum(2 * h for h in hws) + self.d_robot_m + (len(hws) + 2) * self.planning_margin_m

    def record(self) -> dict[str, Any]:
        limits = self.limits
        return {
            "hw_by_character_m": dict(self.hw_by_character_m),
            "character_cycle": list(self.character_cycle),
            "d_robot_m": self.d_robot_m,
            "planning_margin_m": self.planning_margin_m,
            "robot_action_limits": {
                "radius_m": limits.radius_m,
                "vx_mps": [limits.min_vx_mps, limits.max_vx_mps],
                "max_abs_vy_mps": limits.max_vy_mps,
                "max_speed_mps": limits.max_speed_mps,
                "max_abs_omega_radps": limits.max_omega_radps,
                "max_accel_mps2": limits.max_accel_mps2,
                "max_alpha_radps2": limits.max_alpha_radps2,
            },
            "soft_timeout_factor": self.soft_timeout_factor,
            "timeout_reference_speed_mps": self.timeout_reference_speed_mps,
            "goal_tolerance_m": self.goal_tolerance_m,
        }


def _yaml(path: Path) -> dict[str, Any]:
    from omegaconf import OmegaConf

    return OmegaConf.to_container(OmegaConf.load(path), resolve=True)


def load_env_quantities(
    repo: Path, settings: Mapping[str, Any], profile: Mapping[str, Any]
) -> EnvQuantities:
    """E0 quantities from the D13 profile, the robot and MPPI configs and the P5 protocol."""
    envelope = profile.get("envelope", {}).get("half_extent_by_character_m")
    assignment = profile.get("character_assignment")
    if envelope is None or assignment is None:
        raise ConfigurationError(
            "D-ENV needs a D13 profile with half_extent_by_character_m and character_assignment"
        )
    robot = _yaml(repo / ROBOT_CONFIG)
    motion = _yaml(repo / MPPI_CONFIG)["motion_limits"]
    p5 = _yaml(repo / P5_PROTOCOL)
    timeout = next(
        value for value in p5.values() if isinstance(value, dict) and "soft_timeout_factor" in value
    )
    goal = next(
        value for value in p5.values() if isinstance(value, dict) and "goal_tolerance_m" in value
    )
    radius = float(robot["radius_m"])
    if float(motion["min_vx_mps"]) < 0 or motion.get("allow_reverse_recovery"):
        raise ConfigurationError("witness actions exclude reversing (min_vx_mps >= 0)")
    if float(settings["timeout_factor"]) != float(timeout["soft_timeout_factor"]):
        raise ConfigurationError("P1 timeout_factor must equal the D14 soft timeout factor")
    if float(settings["timeout_reference_speed_mps"]) != float(
        timeout["timeout_reference_speed_mps"]
    ):
        raise ConfigurationError("P1 and D14 timeout reference speeds differ")
    return EnvQuantities(
        hw_by_character_m={c: float(v["walk"]) for c, v in envelope.items()},
        character_cycle=tuple(assignment["cycle"]),
        d_robot_m=2 * radius,
        planning_margin_m=float(settings["planning_margin_m"]),
        limits=RobotActionLimits(
            radius_m=radius,
            min_vx_mps=float(motion["min_vx_mps"]),
            max_vx_mps=float(motion["max_vx_mps"]),
            max_vy_mps=float(motion["max_vy_mps"]),
            max_speed_mps=float(motion["max_linear_speed_mps"]),
            max_omega_radps=float(motion["max_omega_radps"]),
            max_accel_mps2=float(motion["max_linear_acceleration_mps2"]),
            max_alpha_radps2=float(motion["max_angular_acceleration_radps2"]),
        ),
        soft_timeout_factor=float(timeout["soft_timeout_factor"]),
        timeout_reference_speed_mps=float(timeout["timeout_reference_speed_mps"]),
        goal_tolerance_m=float(goal["goal_tolerance_m"]),
    )


# --------------------------------------------------------------------------- nominal tracks


@dataclass(frozen=True, slots=True)
class RouteLeg:
    """Walk to ``target_xy`` at ``speed``; do not leave before ``depart_s`` (hold in place)."""

    target_xy: tuple[float, float]
    depart_s: float = 0.0


def nominal_track(
    start_xy: Sequence[float],
    legs: Sequence[RouteLeg],
    speed_mps: float,
    horizon_s: float,
    dt_s: float = TRACK_DT_S,
) -> np.ndarray:
    """Non-yielding nominal positions ``[T + 1, 2]`` at ``t = k dt``: holds until each leg's
    departure time, walks straight at ``speed_mps``, then stays at the final target."""
    if speed_mps <= 0:
        raise ValueError("nominal speed must be positive")
    steps = math.ceil(horizon_s / dt_s - 1e-9)
    out = np.empty((steps + 1, 2))
    x, y = float(start_xy[0]), float(start_xy[1])
    leg = 0
    out[0] = (x, y)
    for k in range(1, steps + 1):
        budget = speed_mps * dt_s
        t0 = (k - 1) * dt_s
        while leg < len(legs) and budget > 1e-12:
            target = legs[leg]
            if t0 + 1e-9 < target.depart_s:
                # Hold until departure; the remaining part of this step may be walked.
                wait = min(dt_s, target.depart_s - t0)
                budget -= speed_mps * wait
                t0 += wait
                if budget <= 1e-12:
                    break
            tx, ty = target.target_xy
            remaining = math.hypot(tx - x, ty - y)
            if remaining <= budget:
                x, y, budget = tx, ty, budget - remaining
                leg += 1
            else:
                x += (tx - x) * budget / remaining
                y += (ty - y) * budget / remaining
                budget = 0.0
        out[k] = (x, y)
    return out


def max_shared_cross_section(
    tracks: Mapping[str, np.ndarray],
    hws: Mapping[str, float],
    origin_xy: Sequence[float],
    axis_xy: Sequence[float],
) -> tuple[str, ...]:
    """Humans that share one cross-section (normal to ``axis``) at one time, maximising the
    summed width: body ``i`` covers ``[s_i - hw_i, s_i + hw_i]`` along the axis at time ``t``."""
    norm = math.hypot(axis_xy[0], axis_xy[1])
    ux, uy = axis_xy[0] / norm, axis_xy[1] / norm
    ids = sorted(tracks)
    if len(ids) <= 1:
        return tuple(ids)
    s = np.stack(
        [(tracks[i][:, 0] - origin_xy[0]) * ux + (tracks[i][:, 1] - origin_xy[1]) * uy for i in ids]
    )
    widths = np.array([hws[i] for i in ids])
    best: tuple[float, tuple[str, ...]] = (0.0, ())
    for t in range(s.shape[1]):
        lo, hi = s[:, t] - widths, s[:, t] + widths
        # For intervals, a common point exists iff max(lo) <= min(hi); scanning the left
        # endpoints finds every maximal set sharing a point.
        for point in lo:
            members = tuple(ids[j] for j in range(len(ids)) if lo[j] <= point + 1e-12 <= hi[j] + 2e-12)
            total = sum(2 * hws[i] for i in members)
            if (total, len(members)) > (best[0], len(best[1])):
                best = (total, members)
    return best[1]


def counterflow_lane_violations(
    routes: Mapping[str, Sequence[Sequence[float]]],
    hws: Mapping[str, float],
    margin_m: float,
) -> list[str]:
    """E1.4: opposite-direction parallel routes must keep lanes ``hw(a) + hw(b) + m`` apart."""
    out = []
    ids = sorted(routes)
    for i, a in enumerate(ids):
        for b in ids[i + 1 :]:
            (ax, ay), (agx, agy) = routes[a][0], routes[a][-1]
            (bx, by), (bgx, bgy) = routes[b][0], routes[b][-1]
            la, lb = math.hypot(agx - ax, agy - ay), math.hypot(bgx - bx, bgy - by)
            if la <= 0 or lb <= 0:
                continue
            da = ((agx - ax) / la, (agy - ay) / la)
            db = ((bgx - bx) / lb, (bgy - by) / lb)
            dot = da[0] * db[0] + da[1] * db[1]
            if dot > -0.99:
                continue  # not counter-flow on parallel lanes
            lane = abs(da[0] * (by - ay) - da[1] * (bx - ax))
            need = hws[a] + hws[b] + margin_m
            if lane < need - 1e-9:
                out.append(f"{a}/{b} counter-flow lanes {lane:.3f} m < {need:.3f} m")
    return out


def nominal_width(case: Mapping[str, Any]) -> float:
    """Width used for IDs and strata (E3: a corridor may be widened by delta)."""
    if "width_nominal_m" in case:
        return float(case["width_nominal_m"])
    return float(case["corridor_geometry"]["corridor_width_m"])


def validate_catalog_env_rules(catalog: Mapping[str, Any]) -> None:
    """E1 on a compiled catalog: more than one human only where ``W >= W_multi_min``; MG only
    in such cells; every compiled case carries its ``env_rules`` record."""
    if catalog.get("profile", {}).get("d_env") is None:
        return
    for case in catalog["cases"]:
        record = case.get("env_rules")
        if record is None:
            raise ValueError(f"{case['case_id']}: missing env_rules")
        people = case["people_count"]
        if record["roster_rule"] == "open_space":
            continue  # E1 governs corridors; OS rooms are checked by their witness (E2/E4)
        if people > 1 and record["width_actual_m"] < record["w_multi_min_m"] - 1e-9:
            raise ValueError(
                f"{case['case_id']}: {people} humans below W_multi_min "
                f"({record['width_actual_m']} < {record['w_multi_min_m']:.4f} m)"
            )
        if case["scenario_card_id"] == "MG" and not record["multi_human_allowed"]:
            raise ValueError(f"{case['case_id']}: MG below W_multi_min")
    _validate_witnesses(catalog)


def _validate_witnesses(catalog: Mapping[str, Any]) -> None:
    """E2 invariant: every case carries a witness that re-verifies exactly (the stored actions,
    the stored geometry and the nominal human trajectories); no UNKNOWN or INFEASIBLE case."""
    from .human_lanes import free_space_polygon
    from .solvability import case_problem, verify_witness

    quantities = catalog["env_quantities"]
    limits = quantities["robot_action_limits"]
    env = EnvQuantities(
        hw_by_character_m=quantities["hw_by_character_m"],
        character_cycle=tuple(quantities["character_cycle"]),
        d_robot_m=quantities["d_robot_m"],
        planning_margin_m=quantities["planning_margin_m"],
        limits=RobotActionLimits(
            radius_m=limits["radius_m"],
            min_vx_mps=limits["vx_mps"][0],
            max_vx_mps=limits["vx_mps"][1],
            max_vy_mps=limits["max_abs_vy_mps"],
            max_speed_mps=limits["max_speed_mps"],
            max_omega_radps=limits["max_abs_omega_radps"],
            max_accel_mps2=limits["max_accel_mps2"],
            max_alpha_radps2=limits["max_alpha_radps2"],
        ),
        soft_timeout_factor=quantities["soft_timeout_factor"],
        timeout_reference_speed_mps=quantities["timeout_reference_speed_mps"],
        goal_tolerance_m=quantities["goal_tolerance_m"],
    )
    layouts = catalog["geometry_by_layout_id"]
    for case in catalog["cases"]:
        record = case.get("solvability")
        if record is None or record.get("status") != "WITNESS":
            raise ValueError(f"{case['case_id']}: no witness (UNKNOWN/INFEASIBLE never enter)")
        polygon = free_space_polygon(layouts[case["layout_id"]]["free_space_polygon_world_m"])
        from .solvability import noncooperative_wall_blocked

        if record["noncooperative_allowed"] and noncooperative_wall_blocked(case, polygon):
            raise ValueError(f"{case['case_id']}: NC allowed although an NC path hits a wall")
        nc_config = case.get("backend_configs", {}).get("scripted_noncoop")
        if nc_config is not None and "noncooperative_reference_paths" in case:
            bent = {
                h: p["path_xy_m"]
                for h, p in case["noncooperative_reference_paths"].items()
                if not p["straight"] and p["path_xy_m"]
            }
            if nc_config.get("reference_paths_xy_m", {}) != bent:
                raise ValueError(f"{case['case_id']}: NC backend paths differ from the case reference paths")
        for mode, key in (("nominal", "nominal"), ("noncooperative", "noncooperative")):
            result = record[key]
            if key == "noncooperative" and not record["noncooperative_allowed"]:
                continue
            problem, _ = case_problem(case, polygon, env, mode=mode)
            check = verify_witness(problem, result["witness"]["actions_vx_vy_omega"])
            if not check["valid"]:
                raise ValueError(f"{case['case_id']}: {mode} witness fails the exact check {check}")


def choose_width_delta(
    results: Mapping[float, Mapping[str, int | None]],
    *,
    exclude_min: int,
    required: Sequence[str] = (),
) -> dict[str, Any]:
    """E3.2: the smallest delta at which every backend keeps every human below the guard
    exclusion threshold (one geometry, so one delta for all backends).

    ``None`` marks a backend the measurement could not run at that delta. Every backend in
    ``required`` (those measured at the nominal width) must be measured and pass; a backend
    the harness never ran is not evidence either way. No delta passes: keep delta 0 and leave
    the case to guard QA (limitation)."""
    for delta in sorted(results):
        row = results[delta]
        if any(row.get(b) is None for b in required):
            continue
        values = [v for v in row.values() if v is not None]
        if values and all(v < exclude_min for v in values):
            return {"delta_m": delta, "status": "widened"}
    return {"delta_m": 0.0, "status": "guard_qa_limitation"}
