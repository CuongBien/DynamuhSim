"""D-ENV E5: screen OS candidates with the natural closed-loop MPPI run (decision 2026-12-06).

The screening run uses the dataset runtime: the cooperation layer of the case, the
``full_p22_vga`` sensors, the D13 articulated humans, the frozen MPPI baseline in
``record_only`` deadline mode (D20) and the P5 goal/contact termination. Only a summary is kept.

"MPPI hard" when the natural run shows at least one of:

* ``stall``: robot speed below 0.05 m/s for at least 2 s while not at the goal;
* ``oscillation``: the commanded ``vy`` (with ``|vy| > 0.1``) changes sign at least 3 times
  within 3 s;
* ``timeout``: the run ends on its time budget;
* ``collision``: the run ends on robot contact.
"""

from __future__ import annotations

import hashlib
from copy import deepcopy
from pathlib import Path
from typing import Any

import numpy as np
from omegaconf import OmegaConf

STALL_SPEED_MPS = 0.05
STALL_MIN_S = 2.0
OSCILLATION_VY_MPS = 0.1
OSCILLATION_FLIPS = 3
OSCILLATION_WINDOW_S = 3.0


def screening_seed(case_id: str) -> int:
    return int.from_bytes(hashlib.sha256(f"os_screening|{case_id}".encode()).digest()[:4], "big")


def screening_sim_config(
    case: dict[str, Any],
    *,
    repo: Path,
    backend_id: str,
    reaction_class: str,
    episode_seed: int,
    sensors: str = "full_p22_vga",
) -> Any:
    """Runtime config of one natural screening run of a catalog case."""
    from narrow_nav.simulation.configuration import compose_config

    from .cooperation import (
        build_cooperation_runtime_config,
        load_cooperation_config,
        resolve_cooperation_settings,
    )
    from .human_articulation_profile import apply_profile, load_profile

    p1 = OmegaConf.load(repo / "configs/dataset/p1_provisional.yaml")
    profile = load_profile(repo / p1.human_articulation_profile, repo_root=repo)
    p5 = OmegaConf.load(repo / "configs/evaluation/p5_protocol_v1.yaml")
    goal_tol = next(
        float(v["goal_tolerance_m"]) for v in OmegaConf.to_container(p5).values()
        if isinstance(v, dict) and "goal_tolerance_m" in v
    )
    coop, _ = resolve_cooperation_settings(
        load_cooperation_config(repo / "configs/dataset/cooperation_v1.yaml"),
        case,
        backend_id=backend_id,
        episode_seed=episode_seed,
        reaction_classes=reaction_class,
        variants="steady",
        human_collider_mode=profile["simulation"]["human_collider_mode"],
    )
    base = build_cooperation_runtime_config(
        case,
        backend_id=backend_id,
        episode_seed=episode_seed,
        cooperation_block=coop,
        duration_ns=round(float(case["timeout_s"]) * 1e9 / 50_000_000) * 50_000_000,
        human_visuals="proxy",
        terminate_on_contact=True,
    )
    raw = OmegaConf.to_container(base, resolve=True)
    sensor_cfg = compose_config(
        repo / "configs",
        overrides=(
            "robots=mecanum_robot",
            f"sensors={sensors}",
            "simulation.observation_sensors=[depth,lidar,imu,wheel_encoder,odometry]",
        ),
    )
    raw["sensors"] = OmegaConf.to_container(sensor_cfg.sensors, resolve=True)
    raw["simulation"]["observation_sensors"] = ["depth", "lidar", "imu", "wheel_encoder", "odometry"]
    raw["experiments"]["goal_tolerance_m"] = goal_tol
    raw["experiments"]["goal_strict_inequality"] = False
    raw["experiments"]["terminate_on_contact"] = True
    return OmegaConf.create(apply_profile(raw, profile)), goal_tol


def classify(
    times_s: np.ndarray,
    robot_xy: np.ndarray,
    cmd_vy: np.ndarray,
    goal_xy: tuple[float, float],
    goal_tolerance_m: float,
    end_reason: str,
) -> tuple[bool, list[str], dict[str, float]]:
    """Hard reasons of one natural run (see module docstring)."""
    reasons = []
    dt = np.diff(times_s)
    speed = np.hypot(*np.diff(robot_xy, axis=0).T) / dt
    at_goal = np.hypot(robot_xy[1:, 0] - goal_xy[0], robot_xy[1:, 1] - goal_xy[1]) <= goal_tolerance_m
    slow = (speed < STALL_SPEED_MPS) & ~at_goal
    longest = run = 0.0
    for k, s in enumerate(slow):
        run = run + dt[k] if s else 0.0
        longest = max(longest, run)
    if longest >= STALL_MIN_S - 1e-9:
        reasons.append("stall")
    strong = [(t, np.sign(v)) for t, v in zip(times_s[: len(cmd_vy)], cmd_vy, strict=True) if abs(v) > OSCILLATION_VY_MPS]
    flips = [strong[k][0] for k in range(1, len(strong)) if strong[k][1] != strong[k - 1][1]]
    most = 0
    for k, t0 in enumerate(flips):
        most = max(most, sum(1 for t in flips[k:] if t - t0 <= OSCILLATION_WINDOW_S + 1e-9))
    if most >= OSCILLATION_FLIPS:
        reasons.append("oscillation")
    if end_reason in ("time_budget", "timeout", "truncated"):
        reasons.append("timeout")
    if end_reason in ("robot_contact", "collision"):
        reasons.append("collision")
    return bool(reasons), reasons, {"longest_stall_s": float(longest), "max_vy_flips_3s": int(most)}


def run_screening_episode(
    case: dict[str, Any],
    *,
    repo: Path,
    backend_id: str = "orca",
    reaction_class: str = "H2",
    sensors: str = "full_p22_vga",
) -> dict[str, Any]:
    """One natural MPPI run of ``case``; returns only the screening summary."""
    from narrow_nav.core.actions import RobotAction
    from narrow_nav.navigation import load_mppi_baseline_config
    from narrow_nav.perception.policy_view import assert_policy_view_clean
    from narrow_nav.perception.synchronizer import ActionSubtick

    from .action_branching import _build_closed_loop_runtime

    seed = screening_seed(case["case_id"])
    sim_cfg, goal_tol = screening_sim_config(
        case, repo=repo, backend_id=backend_id, reaction_class=reaction_class,
        episode_seed=seed, sensors=sensors,
    )
    mppi_cfg = load_mppi_baseline_config(repo / "configs/navigation/mppi_baseline_v1.yaml")
    rt = _build_closed_loop_runtime(
        deepcopy(sim_cfg), ep_id="os_screening", mppi_cfg=mppi_cfg, mppi_seed=100000 + seed % 100000,
        human_backend_id=backend_id, include_depth=True,
    )
    times, robot, cmd_vy, past = [], [], [], []
    try:
        rt.engine.load(sim_cfg)
        obs = rt.engine.reset(seed=seed)
        rt.sync.ingest_observation(obs)
        truth = rt.engine.get_ground_truth()
        times.append(truth.stamp.timestamp.time_ns / 1e9)
        robot.append((truth.robot.pose.x, truth.robot.pose.y))
        tick = 0
        while True:
            t_ns = obs.stamp.timestamp.time_ns
            view = rt.reader.build_view(t_ns, tick=tick, past_actions=past)
            assert_policy_view_clean(view)
            plan = rt.controller.plan(view)
            cmd_vy.append(float(plan.cmd_filtered.linear_y))
            res = rt.engine.step(RobotAction(entity_id=truth.robot.entity_id, velocity=plan.cmd_filtered,
                                             timestamp=truth.stamp.timestamp))
            lim = res.limited.robot.velocity
            past.append(ActionSubtick(t_ns, res.observation.stamp.timestamp.time_ns, lim.linear_x, lim.linear_y, lim.angular_z))
            rt.sync.ingest_samples(res.sensor_samples)
            obs, truth = res.observation, res.ground_truth
            times.append(truth.stamp.timestamp.time_ns / 1e9)
            robot.append((truth.robot.pose.x, truth.robot.pose.y))
            tick += 1
            if res.terminated or res.truncated:
                break
        meta = rt.engine.get_metadata()
    finally:
        rt.engine.close()
    goal = tuple(case["actors"]["robot"]["goal_world_m"])
    hard, reasons, stats = classify(
        np.asarray(times), np.asarray(robot), np.asarray(cmd_vy), goal, goal_tol, str(meta.end_reason)
    )
    return {
        "case_id": case["case_id"],
        "backend": backend_id,
        "reaction_class": reaction_class,
        "episode_seed": seed,
        "end_reason": str(meta.end_reason),
        "status": str(meta.status),
        "duration_s": times[-1],
        "mppi_hard": hard,
        "mppi_hard_reasons": reasons,
        **stats,
    }
