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


class HardEventDetector:
    """Incremental "MPPI hard" detector, shared by the offline ``classify`` and the online
    early stop (C5), so both see the same events at the same times.

    Feed, per control tick ``k``: ``command(t_k, vy_k)`` (the filtered command issued at
    ``t_k``), then ``motion(t_{k+1}, xy_{k+1})`` (the pose after the step). ``events`` lists
    ``(reason, time_s)`` in the order they complete; ``finish`` adds timeout / collision."""

    def __init__(self, start_xy, goal_xy, goal_tolerance_m: float) -> None:
        self.goal, self.tol = (float(goal_xy[0]), float(goal_xy[1])), float(goal_tolerance_m)
        self.prev_t, self.prev_xy = None, (float(start_xy[0]), float(start_xy[1]))
        self.run = self.longest = 0.0
        self.last_sign = None
        self.flips: list[float] = []
        self.most = 0
        self.events: list[tuple[str, float]] = []

    def start(self, t0: float) -> None:
        self.prev_t = float(t0)

    def command(self, t: float, vy: float) -> None:
        if not abs(vy) > OSCILLATION_VY_MPS:
            return
        sign = np.sign(vy)
        if self.last_sign is not None and sign != self.last_sign:
            self.flips.append(float(t))
            count = sum(1 for f in self.flips if t - f <= OSCILLATION_WINDOW_S + 1e-9)
            self.most = max(self.most, count)
            if self.most >= OSCILLATION_FLIPS and not any(r == "oscillation" for r, _ in self.events):
                self.events.append(("oscillation", float(t)))
        self.last_sign = sign

    def motion(self, t: float, xy) -> None:
        dt = t - self.prev_t
        speed = np.hypot(xy[0] - self.prev_xy[0], xy[1] - self.prev_xy[1]) / dt
        at_goal = np.hypot(xy[0] - self.goal[0], xy[1] - self.goal[1]) <= self.tol
        self.run = self.run + dt if (speed < STALL_SPEED_MPS and not at_goal) else 0.0
        self.longest = max(self.longest, self.run)
        if self.longest >= STALL_MIN_S - 1e-9 and not any(r == "stall" for r, _ in self.events):
            self.events.append(("stall", float(t)))
        self.prev_t, self.prev_xy = float(t), (float(xy[0]), float(xy[1]))

    def finish(self, end_reason: str, t_end: float) -> None:
        if end_reason in ("time_budget", "timeout", "truncated"):
            self.events.append(("timeout", float(t_end)))
        if end_reason in ("robot_contact", "collision"):
            self.events.append(("collision", float(t_end)))

    def stats(self) -> dict[str, Any]:
        return {"longest_stall_s": float(self.longest), "max_vy_flips_3s": int(self.most)}


REASON_ORDER = ("stall", "oscillation", "timeout", "collision")


def classify(
    times_s: np.ndarray,
    robot_xy: np.ndarray,
    cmd_vy: np.ndarray,
    goal_xy: tuple[float, float],
    goal_tolerance_m: float,
    end_reason: str,
) -> tuple[bool, list[str], dict[str, Any]]:
    """Hard reasons of one natural run (see module docstring); ``stats["first_event"]`` is the
    reason that completes first (the early-stop reason)."""
    det = HardEventDetector(robot_xy[0], goal_xy, goal_tolerance_m)
    det.start(times_s[0])
    for k in range(len(robot_xy) - 1):
        if k < len(cmd_vy):
            det.command(times_s[k], cmd_vy[k])
        det.motion(times_s[k + 1], robot_xy[k + 1])
    det.finish(end_reason, times_s[-1])
    reasons = [r for r in REASON_ORDER if any(e == r for e, _ in det.events)]
    stats = det.stats()
    stats["first_event"] = list(det.events[0]) if det.events else None
    return bool(reasons), reasons, stats


def mppi_seed(case_id: str, k: int) -> int:
    """B5: the k-th fixed MPPI seed of a candidate (hash of the case, i.e. of pattern x room x
    trial). Seed 0 is the single-seed screening seed of the first E5 tooling."""
    if k == 0:
        return 100000 + screening_seed(case_id) % 100000
    digest = hashlib.sha256(f"os_screening_mppi|{case_id}|{k}".encode()).digest()[:4]
    return 100000 + int.from_bytes(digest, "big") % 100000


SCREENING_SEEDS = 3


def screen_case(
    case: dict[str, Any], *, repo: Path, sensors: str = "full_p22_vga", early_stop: bool = True,
    backend_id: str = "orca", reaction_class: str = "H2",
) -> dict[str, Any]:
    """B5: up to three MPPI seeds; hard when at least 2 of 3 seeds are hard. With
    ``early_stop`` (C5) a seed stops at its first hard event, and seed 3 runs only when the
    first two disagree (two agreeing seeds already are the majority of three)."""
    runs = []
    for k in range(SCREENING_SEEDS):
        if early_stop and k == 2 and runs[0]["mppi_hard"] == runs[1]["mppi_hard"]:
            break
        runs.append(
            run_screening_episode(
                case, repo=repo, backend_id=backend_id, reaction_class=reaction_class, sensors=sensors,
                mppi_seed_override=mppi_seed(case["case_id"], k), early_stop=early_stop,
            )
        )
    hard_runs = sum(r["mppi_hard"] for r in runs)
    return {
        "case_id": case["case_id"],
        "backend": backend_id,
        "reaction_class": reaction_class,
        "sensor_mode": "full",
        # Three seeds: majority. Two seeds (early stop): they agree, so either one.
        "mppi_hard": hard_runs >= 2 if len(runs) == SCREENING_SEEDS else bool(runs[0]["mppi_hard"]),
        "mppi_hard_rate": hard_runs / len(runs),
        "seeds_run": len(runs),
        "early_stop": len(runs) < SCREENING_SEEDS,
        "mppi_hard_reasons": sorted({r for run in runs if run["mppi_hard"] for r in run["mppi_hard_reasons"]}),
        "seeds": runs,
    }


def screening_fingerprints(repo: Path) -> dict[str, str]:
    """A4: inputs that decide a screening result (MPPI, sensors, backends, generator)."""
    paths = (
        "configs/navigation/mppi_baseline_v1.yaml",
        "configs/sensors/full_p22_vga.yaml",
        "configs/sensors/full_p22.yaml",
        "configs/sensors/d435i_vga.yaml",
        "configs/humans/orca.yaml",
        "configs/humans/scripted_noncoop.yaml",
        "configs/dataset/cooperation_v1.yaml",
        "src/narrow_nav/dataset/mppi_screening.py",
        "src/narrow_nav/dataset/open_space.py",
        "src/narrow_nav/dataset/nc_paths.py",
        "src/narrow_nav/dataset/witness_replay.py",
        "src/narrow_nav/humans/scripted_noncoop.py",
        "src/narrow_nav/visualization/human_animation.py",
    )
    return {p: hashlib.sha256((repo / p).read_bytes()).hexdigest() for p in paths}


def run_screening_episode(
    case: dict[str, Any],
    *,
    repo: Path,
    backend_id: str = "orca",
    reaction_class: str = "H2",
    sensors: str = "full_p22_vga",
    mppi_seed_override: int | None = None,
    early_stop: bool = False,
    keep_trajectory: bool = False,
) -> dict[str, Any]:
    """One natural MPPI run of ``case``; returns only the screening summary.

    ``early_stop`` (C5) ends the run at its first hard event (``end_reason`` then is
    ``screening_early_stop``); a run without a hard event always runs to its goal or budget.
    ``trajectory_sha256`` digests the robot and human positions up to the last tick run."""
    from narrow_nav.core.actions import RobotAction
    from narrow_nav.navigation import load_mppi_baseline_config
    from narrow_nav.perception.policy_view import assert_policy_view_clean
    from narrow_nav.perception.synchronizer import ActionSubtick

    from .action_branching import _build_closed_loop_runtime

    seed = screening_seed(case["case_id"])
    mppi = 100000 + seed % 100000 if mppi_seed_override is None else int(mppi_seed_override)
    sim_cfg, goal_tol = screening_sim_config(
        case, repo=repo, backend_id=backend_id, reaction_class=reaction_class,
        episode_seed=seed, sensors=sensors,
    )
    mppi_cfg = load_mppi_baseline_config(repo / "configs/navigation/mppi_baseline_v1.yaml")
    rt = _build_closed_loop_runtime(
        deepcopy(sim_cfg), ep_id="os_screening", mppi_cfg=mppi_cfg, mppi_seed=mppi,
        human_backend_id=backend_id, include_depth=True,
    )
    goal = tuple(case["actors"]["robot"]["goal_world_m"])
    times, robot, humans, cmd_vy, past = [], [], [], [], []
    stopped = False
    try:
        rt.engine.load(sim_cfg)
        obs = rt.engine.reset(seed=seed)
        rt.sync.ingest_observation(obs)
        truth = rt.engine.get_ground_truth()
        times.append(truth.stamp.timestamp.time_ns / 1e9)
        robot.append((truth.robot.pose.x, truth.robot.pose.y))
        humans.append([(h.pose.x, h.pose.y) for h in truth.humans])
        detector = HardEventDetector(robot[0], goal, goal_tol)
        detector.start(times[0])
        tick = 0
        while True:
            t_ns = obs.stamp.timestamp.time_ns
            view = rt.reader.build_view(t_ns, tick=tick, past_actions=past)
            assert_policy_view_clean(view)
            plan = rt.controller.plan(view)
            cmd_vy.append(float(plan.cmd_filtered.linear_y))
            detector.command(times[-1], cmd_vy[-1])
            res = rt.engine.step(RobotAction(entity_id=truth.robot.entity_id, velocity=plan.cmd_filtered,
                                             timestamp=truth.stamp.timestamp))
            lim = res.limited.robot.velocity
            past.append(ActionSubtick(t_ns, res.observation.stamp.timestamp.time_ns, lim.linear_x, lim.linear_y, lim.angular_z))
            rt.sync.ingest_samples(res.sensor_samples)
            obs, truth = res.observation, res.ground_truth
            times.append(truth.stamp.timestamp.time_ns / 1e9)
            robot.append((truth.robot.pose.x, truth.robot.pose.y))
            humans.append([(h.pose.x, h.pose.y) for h in truth.humans])
            detector.motion(times[-1], robot[-1])
            tick += 1
            if res.terminated or res.truncated:
                break
            if early_stop and detector.events:
                stopped = True
                break
        meta = rt.engine.get_metadata()
    finally:
        rt.engine.close()
    end_reason = "screening_early_stop" if stopped else str(meta.end_reason)
    hard, reasons, stats = classify(
        np.asarray(times), np.asarray(robot), np.asarray(cmd_vy), goal, goal_tol,
        "goal_reached" if stopped else end_reason,
    )
    digest = hashlib.sha256()
    digest.update(np.asarray(robot, dtype=np.float64).tobytes())
    digest.update(np.asarray(humans, dtype=np.float64).tobytes())
    out = {
        "case_id": case["case_id"],
        "backend": backend_id,
        "reaction_class": reaction_class,
        "episode_seed": seed,
        "mppi_seed": mppi,
        "end_reason": end_reason,
        "status": "early_stop" if stopped else str(meta.status),
        "duration_s": times[-1],
        "ticks": len(times) - 1,
        "final_robot_xy": [float(v) for v in robot[-1]],
        "trajectory_sha256": digest.hexdigest(),
        "mppi_hard": hard,
        "mppi_hard_reasons": reasons,
        **stats,
    }
    if keep_trajectory:
        out["trajectory"] = {"time_s": np.asarray(times), "robot_xy": np.asarray(robot),
                             "human_xy": np.asarray(humans), "cmd_vy": np.asarray(cmd_vy)}
    return out
