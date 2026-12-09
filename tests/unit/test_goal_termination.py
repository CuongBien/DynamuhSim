"""Q1 (researcher 2026-12-09): the engine ends an episode with the P5 goal test.

Plan p1-v8 writes ``experiments.goal_tolerance_m`` and ``goal_strict_inequality`` from the P5
protocol (one source). The engine's ``_goal_reached`` and P5's ``goal_distance_satisfied`` must
then agree on either side of epsilon_g and exactly at it (d <= epsilon_g).
"""

from math import nextafter
from pathlib import Path
from types import SimpleNamespace

import pytest

from narrow_nav.dataset.goal_termination import (
    apply_goal_termination,
    check_goal_termination,
    goal_termination_pin,
)
from narrow_nav.evaluation.p5_protocol import (
    goal_distance_satisfied,
    load_p5_protocol_config,
)
from narrow_nav.simulation.lifecycle import SimulationLifecycle

ROOT = Path(__file__).resolve().parents[2]


def _engine_goal(runtime, distance):
    experiments = runtime["experiments"]
    loaded = SimpleNamespace(
        goal_tolerance_m=experiments["goal_tolerance_m"],
        goal_strict_inequality=experiments["goal_strict_inequality"],
        world=SimpleNamespace(scene=SimpleNamespace(robot=SimpleNamespace(goal=SimpleNamespace(x=0.0, y=0.0)))),
    )
    truth = SimpleNamespace(robot=SimpleNamespace(pose=SimpleNamespace(x=distance, y=0.0)))
    return SimulationLifecycle._goal_reached(loaded, truth)


def test_runtime_and_p5_share_one_goal_threshold():
    p5 = load_p5_protocol_config(ROOT / "configs/evaluation/p5_protocol_v1.yaml")
    pin = goal_termination_pin(ROOT)
    assert pin["goal_tolerance_m"] == p5.goal_tolerance_m and pin["goal_comparison"] == p5.goal_comparison
    runtime = apply_goal_termination({"experiments": {"goal_tolerance_m": 0.1}}, pin)
    check_goal_termination(runtime, p5)
    eps = p5.goal_tolerance_m
    for distance in (0.0, 0.1, 0.12, nextafter(eps, 0.0), eps, nextafter(eps, 1.0), 0.5):
        expected = goal_distance_satisfied(distance, goal_tolerance_m=eps, comparison=p5.goal_comparison)
        assert _engine_goal(runtime, distance) is expected, distance
    # The p1-v7 runtime (0.1 m) disagrees with P5 between 0.1 m and epsilon_g: the pilot's near-goal TIMEOUTs.
    stale = {"experiments": {"goal_tolerance_m": 0.1, "goal_strict_inequality": False}}
    assert not _engine_goal(stale, 0.12) and goal_distance_satisfied(0.12, goal_tolerance_m=eps)
    with pytest.raises(ValueError, match="P5 protocol"):
        check_goal_termination(stale, p5)
