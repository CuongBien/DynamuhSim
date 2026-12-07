"""D-ENV B2: open-loop replay of a case's witness in the native simulator (decision 2026-12-07).

The robot executes the stored witness actions (``robot_base`` twists at the initial heading,
one per 100 ms, each held for the native 50 ms control ticks) from reset; the humans run one
backend. No sensor is simulated (open loop, nothing reads them).

* ``scripted_noncoop`` replays the noncooperative witness. It must pass (robot at the goal
  without contact); a failure excludes the case (``witness_replay_fail``).
* Every other backend replays the nominal witness. The result is only recorded
  (``witness_replay_ok`` per backend) because cooperative humans react to the robot.

The same run measures, per human, the motion-guard blocked substeps (the OS guard dry-run of
B5), the minimum centre distance to a wall (A2: an NC human never comes closer than
``r + margin``) and, for OS_CONVERGE, the measured arrival times at the rendezvous slots (B4).
"""

from __future__ import annotations

import hashlib
import math
from copy import deepcopy
from pathlib import Path
from typing import Any

import numpy as np
from omegaconf import OmegaConf

from .cooperation import NONCOOPERATIVE_ENGINE

REPLAY_VERSION = "witness_replay_v1"
# The native robot executes a command about one control tick late, so an open-loop replay
# trails the witness by a few centimetres and stops just short of a goal the witness reaches
# at the tolerance boundary. After the witness, its last command is held at most this long,
# then the robot stops for STOP_S; pass = goal reached without robot contact.
LAG_HOLD_S = 1.0
STOP_S = 1.0
# A human has reached its rendezvous slot within this distance (OS_CONVERGE, B4).
RENDEZVOUS_REACHED_M = 0.15
# Measured arrival spread may exceed the designed spread by at most this (B4).
CONVERGE_TOLERANCE_S = 0.3


def replay_seed(case_id: str, backend_id: str) -> int:
    return int.from_bytes(hashlib.sha256(f"witness_replay|{case_id}|{backend_id}".encode()).digest()[:4], "big")


def replay_sim_config(
    case: dict[str, Any], *, repo: Path, backend_id: str, episode_seed: int, goal_tolerance_m: float,
    reaction_class: str = "H2",
) -> Any:
    """Runtime config without sensors: the case runtime, the D13 profile, one backend."""
    from .cooperation import (
        build_cooperation_runtime_config,
        load_cooperation_config,
        resolve_cooperation_settings,
    )
    from .human_articulation_profile import apply_profile, load_profile

    p1 = OmegaConf.load(repo / "configs/dataset/p1_provisional.yaml")
    profile = load_profile(repo / p1.human_articulation_profile, repo_root=repo)
    duration_ns = round(float(case["timeout_s"]) * 1e9 / 50_000_000) * 50_000_000
    if backend_id == NONCOOPERATIVE_ENGINE:
        raw = deepcopy(case["base_runtime_config"])
        raw["seed"] = int(episode_seed)
        raw["humans"] = deepcopy(case["backend_configs"][backend_id])
        raw["experiments"]["duration_ns"] = duration_ns
        raw.setdefault("simulation", {})["human_visuals"] = "proxy"
    else:
        coop, _ = resolve_cooperation_settings(
            load_cooperation_config(repo / "configs/dataset/cooperation_v1.yaml"),
            case,
            backend_id=backend_id,
            episode_seed=episode_seed,
            reaction_classes=reaction_class,
            variants="steady",
            human_collider_mode=profile["simulation"]["human_collider_mode"],
        )
        raw = OmegaConf.to_container(
            build_cooperation_runtime_config(
                case, backend_id=backend_id, episode_seed=episode_seed, cooperation_block=coop,
                duration_ns=duration_ns, human_visuals="proxy", terminate_on_contact=True,
            ),
            resolve=True,
        )
    raw["simulation"]["observation_sensors"] = []
    raw.pop("sensors", None)
    raw["experiments"]["goal_tolerance_m"] = float(goal_tolerance_m)
    raw["experiments"]["goal_strict_inequality"] = False
    raw["experiments"]["terminate_on_contact"] = True
    return OmegaConf.create(apply_profile(raw, profile))


def _rendezvous(case: dict[str, Any], times: np.ndarray, human_xy: dict[str, np.ndarray]) -> dict[str, Any] | None:
    """OS_CONVERGE: designed vs measured arrival at each rendezvous slot (first leg target)."""
    if case.get("os_pattern") != "OS_CONVERGE":
        return None
    designed, measured = {}, {}
    for human, actor in case["actors"].items():
        legs = actor.get("route_legs") if human != "robot" else None
        if not legs or len(legs) < 2:
            continue
        start = case["actor_route_checks"][human]["interaction_route_xy_m"][0]
        slot = legs[0]["target_xy_m"]
        designed[human] = float(legs[0]["depart_s"]) + math.dist(start, slot) / float(actor["preferred_speed_mps"])
        d = np.hypot(human_xy[human][:, 0] - slot[0], human_xy[human][:, 1] - slot[1])
        hit = np.nonzero(d <= RENDEZVOUS_REACHED_M)[0]
        measured[human] = float(times[hit[0]]) if len(hit) else None
    reached = [v for v in measured.values() if v is not None]
    spread_designed = max(designed.values()) - min(designed.values()) if designed else 0.0
    limit = float(case["os_parameters"].get("arrival_spread_s", 1.5)) + CONVERGE_TOLERANCE_S
    spread = (max(reached) - min(reached)) if len(reached) == len(measured) and reached else None
    return {
        "designed_arrival_s": designed,
        "measured_arrival_s": measured,
        "designed_spread_s": spread_designed,
        "measured_spread_s": spread,
        "spread_limit_s": limit,
        "ok": spread is not None and spread <= limit + 1e-9,
    }


def run_witness_replay(
    case: dict[str, Any],
    *,
    repo: Path,
    backend_id: str,
    goal_tolerance_m: float,
    polygon: Any,
    keep_trajectory: bool = False,
) -> dict[str, Any]:
    """Replay the witness of ``case`` with ``backend_id`` humans; return the summary."""
    from narrow_nav.core.actions import RobotAction
    from narrow_nav.core.types import Twist2D
    from narrow_nav.humans.registry import create_human_backend
    from narrow_nav.simulation.mujoco_engine import MuJoCoEngine

    mode = "noncooperative" if backend_id == NONCOOPERATIVE_ENGINE else "nominal"
    witness = case["solvability"][mode]["witness"]
    actions = witness["actions_vx_vy_omega"]
    seed = replay_seed(case["case_id"], backend_id)
    cfg = replay_sim_config(case, repo=repo, backend_id=backend_id, episode_seed=seed, goal_tolerance_m=goal_tolerance_m)
    control_dt = int(cfg.simulation.control_dt_ns) / 1e9
    hold = max(1, round(float(witness["dt_s"]) / control_dt))
    engine = MuJoCoEngine(human_backend=create_human_backend(backend_id))
    times, robot, humans, blocked, contacts = [], [], {}, {}, []
    min_robot_wall = min_robot_human = math.inf
    end_reason = None
    try:
        engine.load(cfg)
        engine.reset(seed=seed)
        truth = engine.get_ground_truth()

        def record(t) -> None:
            times.append(t.stamp.timestamp.time_ns / 1e9)
            robot.append((t.robot.pose.x, t.robot.pose.y))
            for h in t.humans:
                humans.setdefault(h.entity_id, []).append((h.pose.x, h.pose.y))

        record(truth)
        k = 0
        lag_ticks = round(LAG_HOLD_S / control_dt)
        stop_ticks = round(STOP_S / control_dt)
        n_witness = len(actions) * hold
        while True:
            if k < n_witness:
                a = actions[k // hold]
            elif k < n_witness + lag_ticks:
                a = actions[-1]
            else:
                a = (0.0, 0.0, 0.0)
            res = engine.step(RobotAction(truth.robot.entity_id, Twist2D(*a[:3]), truth.stamp.timestamp))
            truth = res.ground_truth
            record(truth)
            for actor, n in dict(res.human_motion_blocked_substeps_by_actor or ()).items():
                blocked[actor] = blocked.get(actor, 0) + int(n)
            if res.clearance is not None:
                min_robot_wall = min(min_robot_wall, res.clearance.robot_wall_m)
                if res.clearance.robot_human_m is not None:
                    min_robot_human = min(min_robot_human, res.clearance.robot_human_m)
            contacts.extend(e.kind for e in res.contacts if e.kind in ("robot_wall", "robot_human"))
            k += 1
            if res.terminated or res.truncated:
                end_reason = res.end_reason
                break
            if k >= n_witness + lag_ticks + stop_ticks:
                end_reason = "witness_exhausted"
                break
    finally:
        engine.close()
    t = np.asarray(times)
    r = np.asarray(robot)
    hx = {h: np.asarray(v) for h, v in humans.items()}
    planned = np.asarray(witness_positions(case, mode))
    n = min(len(planned), len(r[::hold]))
    deviation = float(np.max(np.hypot(*(r[::hold][:n] - planned[:n]).T))) if n else None
    wall_centre = {}
    from shapely import distance as sh_distance
    from shapely import points as sh_points

    for h, xy in hx.items():
        wall_centre[h] = float(np.min(sh_distance(polygon.boundary, sh_points(xy))))
    out = {
        "version": REPLAY_VERSION,
        "case_id": case["case_id"],
        "backend": backend_id,
        "witness": mode,
        "episode_seed": seed,
        "end_reason": end_reason,
        "contacts": sorted(set(contacts)),
        "reached_goal": end_reason == "goal_reached",
        "ok": end_reason == "goal_reached" and not contacts,
        "duration_s": float(t[-1]),
        "witness_duration_s": float(witness["duration_s"]),
        "after_witness_s": max(0.0, float(t[-1]) - float(witness["duration_s"])),
        "max_deviation_from_witness_m": deviation,
        "min_robot_wall_m": None if math.isinf(min_robot_wall) else float(min_robot_wall),
        "min_robot_human_m": None if math.isinf(min_robot_human) else float(min_robot_human),
        "guard_blocked_substeps": dict(sorted(blocked.items())),
        "guard_blocked_max": max(blocked.values(), default=0),
        "human_min_wall_centre_m": wall_centre,
        "rendezvous": _rendezvous(case, t, hx),
    }
    if keep_trajectory:
        out["trajectory"] = {"time_s": t, "robot_xy": r, "human_xy": hx}
    return out


def witness_positions(case: dict[str, Any], mode: str) -> list[tuple[float, float]]:
    """World positions of the witness at its 100 ms steps (exact kinematic rollout)."""
    from .human_lanes import free_space_polygon  # noqa: F401 - geometry not needed here
    from .solvability import TRACK_DT_S, _rollout

    witness = case["solvability"][mode]["witness"]

    class _P:  # the rollout only reads the start pose and heading
        start_xy = tuple(case["actors"]["robot"]["pose_world_m_rad"][:2])
        heading_rad = float(witness["heading_rad"])

    del TRACK_DT_S
    return [(x, y) for _, x, y in _rollout(_P, witness["actions_vx_vy_omega"], 1)]
