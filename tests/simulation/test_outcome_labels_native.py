"""mppi_hard on a native natural run (researcher 2026-12-07 PM): the label is a function of the
natural branch log, and a bit-exact rerun of that branch yields the same log and label."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from narrow_nav.dataset.outcome_labels import (
    label_natural_reference,
    run_labelled_natural_episode,
)
from tests.simulation.test_action_branching_09_09 import _get_case

ROOT = Path(__file__).resolve().parents[2]


def test_natural_run_label_is_deterministic_and_replays_bit_exact():
    case = _get_case("fa_head_on_w120")
    first = run_labelled_natural_episode(case, repo=ROOT, keep_trajectory=True)
    again = run_labelled_natural_episode(case, repo=ROOT, keep_trajectory=True)
    a, b = first.pop("reference"), again.pop("reference")
    assert first == again
    for field in ("time_ns", "robot_xy", "human_xy", "cmd_vy"):
        assert getattr(a, field).tobytes() == getattr(b, field).tobytes(), field
    assert len(a.cmd_vy) == len(a.time_ns) - 1
    relabel = label_natural_reference(
        a, goal_xy=tuple(case["actors"]["robot"]["goal_world_m"]), goal_tolerance_m=first["goal_tolerance_m"]
    )
    assert all(first[k] == v for k, v in relabel.items())
    assert first["label_version"] == "mppi_hard_v1" and isinstance(first["mppi_hard"], bool)
    assert np.isfinite(a.robot_xy).all()
