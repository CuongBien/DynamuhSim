"""Post-collection outcome label ``mppi_hard`` (researcher decision 2026-12-07 PM).

The dataset does not select cases on MPPI results (practice of Waymo Open Motion, nuPlan,
Argoverse 2, SONG). ``mppi_hard`` is a REPORT label computed after collection from the log of
the natural closed-loop branch, with the four criteria of the former E5 screening tool
(commit 1ba97395; same code, now an offline labeller):

* ``stall``: robot speed below 0.05 m/s for at least 2 s while not at the goal;
* ``oscillation``: the commanded ``vy`` (with ``|vy| > 0.1``) changes sign at least 3 times
  within 3 s;
* ``timeout``: the run ends on its time budget;
* ``collision``: the run ends on robot contact.

``mppi_hard_reason`` is the event that completes first. The label is a pure function of the
logged run, so a bit-exact replay of the natural branch yields the same label.
"""

from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Any

import numpy as np
from omegaconf import OmegaConf

LABEL_VERSION = "mppi_hard_v1"
STALL_SPEED_MPS = 0.05
STALL_MIN_S = 2.0
OSCILLATION_VY_MPS = 0.1
OSCILLATION_FLIPS = 3
OSCILLATION_WINDOW_S = 3.0


def natural_seeds(case_id: str) -> tuple[int, int]:
    """(episode seed, MPPI seed) of the dry-run natural episode of a case (hash of its ID)."""
    seed = int.from_bytes(hashlib.sha256(f"d_env_natural|{case_id}".encode()).digest()[:4], "big")
    return seed, 100000 + seed % 100000


def natural_sim_config(
    case: dict[str, Any],
    *,
    repo: Path,
    backend_id: str,
    reaction_class: str,
    episode_seed: int,
    sensors: str = "full_p22_vga",
) -> Any:
    """Runtime config of the natural MPPI run of a catalog case (the dataset runtime)."""
    from narrow_nav.simulation.configuration import compose_config

    from .cooperation import (
        NONCOOPERATIVE_CLASS,
        NONCOOPERATIVE_ENGINE,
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
    nc = backend_id == NONCOOPERATIVE_ENGINE
    if nc and reaction_class != NONCOOPERATIVE_CLASS:
        raise ValueError("the scripted noncooperative diagnostic requires class NC")
    coop = {}
    if not nc:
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
    if nc:
        raw["humans"].pop("cooperation")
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


def label_natural_run(
    time_ns: np.ndarray,
    robot_xy: np.ndarray,
    cmd_vy: np.ndarray,
    *,
    goal_xy: tuple[float, float],
    goal_tolerance_m: float,
    end_reason: str,
) -> dict[str, Any]:
    """``mppi_hard`` label of one natural run log (control ticks, commands, end reason)."""
    hard, reasons, stats = classify(
        np.asarray(time_ns, dtype=np.int64) / 1e9, np.asarray(robot_xy, dtype=np.float64),
        np.asarray(cmd_vy, dtype=np.float64), goal_xy, goal_tolerance_m, end_reason,
    )
    first = stats.pop("first_event")
    return {
        "label_version": LABEL_VERSION,
        "mppi_hard": hard,
        "mppi_hard_reason": None if first is None else first[0],
        "mppi_hard_first_event_s": None if first is None else first[1],
        "mppi_hard_reasons": reasons,
        **stats,
    }


def label_natural_reference(reference, *, goal_xy, goal_tolerance_m: float) -> dict[str, Any]:
    """Label of a ``NaturalReferenceTrajectory`` (it must carry ``cmd_vy``)."""
    if reference.cmd_vy is None:
        raise ValueError("the natural run log has no commanded vy")
    return label_natural_run(
        reference.time_ns, reference.robot_xy, reference.cmd_vy, goal_xy=goal_xy,
        goal_tolerance_m=goal_tolerance_m, end_reason=reference.end_reason,
    )


def run_labelled_natural_episode(
    case: dict[str, Any],
    *,
    repo: Path,
    backend_id: str = "orca",
    reaction_class: str = "H2",
    sensors: str = "full_p22_vga",
    seeds: tuple[int, int] | None = None,
    keep_trajectory: bool = False,
) -> dict[str, Any]:
    """One natural closed-loop MPPI episode of ``case`` with the production runtime, labelled."""
    from narrow_nav.navigation import load_mppi_baseline_config

    from .action_branching import run_natural_reference_episode

    episode_seed, mppi_seed = seeds or natural_seeds(case["case_id"])
    sim_cfg, goal_tol = natural_sim_config(
        case, repo=repo, backend_id=backend_id, reaction_class=reaction_class,
        episode_seed=episode_seed, sensors=sensors,
    )
    ref = run_natural_reference_episode(
        sim_cfg, episode_seed=episode_seed, mppi_seed=mppi_seed, human_backend_id=backend_id,
        mppi_cfg=load_mppi_baseline_config(repo / "configs/navigation/mppi_baseline_v1.yaml"),
        include_depth=True,
    )
    goal = tuple(case["actors"]["robot"]["goal_world_m"])
    label = label_natural_reference(ref, goal_xy=goal, goal_tolerance_m=goal_tol)
    digest = hashlib.sha256()
    digest.update(np.ascontiguousarray(ref.robot_xy).tobytes())
    digest.update(np.ascontiguousarray(ref.human_xy).tobytes())
    out = {
        "case_id": case["case_id"],
        "backend": backend_id,
        "reaction_class": reaction_class,
        "episode_seed": episode_seed,
        "mppi_seed": mppi_seed,
        "end_reason": ref.end_reason,
        "duration_s": float(ref.time_ns[-1]) / 1e9,
        "ticks": int(len(ref.time_ns) - 1),
        "final_robot_xy": [float(v) for v in ref.robot_xy[-1]],
        "trajectory_sha256": digest.hexdigest(),
        "goal_tolerance_m": goal_tol,
        **label,
    }
    if keep_trajectory:
        out["reference"] = ref
    return out
