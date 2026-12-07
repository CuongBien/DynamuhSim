"""Post-collection label mppi_hard (researcher 2026-12-07 PM): the four former E5 criteria as an
offline labeller of the natural branch log; deterministic, first event as the reason."""

from __future__ import annotations

import numpy as np

from narrow_nav.dataset.outcome_labels import (
    HardEventDetector,
    classify,
    label_natural_run,
)

GOAL = (10.0, 0.0)


def _run(speeds, vy=None, dt=0.05):
    t = np.arange(len(speeds) + 1) * dt
    x = np.concatenate([[0.0], np.cumsum(np.asarray(speeds) * dt)])
    return t, np.stack([x, np.zeros_like(x)], axis=1), np.asarray(vy if vy is not None else [0.0] * len(speeds))


def test_hard_reasons():
    t, xy, vy = _run([0.4] * 40 + [0.0] * 41 + [0.4] * 40)  # 2.05 s standing still
    hard, reasons, stats = classify(t, xy, vy, GOAL, 0.33, "goal_reached")
    assert hard and reasons == ["stall"] and stats["longest_stall_s"] >= 2.0
    t, xy, vy = _run([0.4] * 120, vy=[0.2] * 10 + [-0.2] * 10 + [0.2] * 10 + [-0.2] * 10 + [0.0] * 80)
    assert classify(t, xy, vy, GOAL, 0.33, "goal_reached")[1] == ["oscillation"]
    t, xy, vy = _run([0.4] * 128, vy=[0.2] * 32 + [-0.2] * 32 + [0.2] * 32 + [-0.2] * 32)
    assert classify(t, xy, vy, GOAL, 0.33, "goal_reached")[1] == []  # flips 1.6 s apart: 3 span 3.2 s
    t, xy, vy = _run([0.4] * 120)
    assert classify(t, xy, vy, GOAL, 0.33, "time_budget")[1] == ["timeout"]
    assert classify(t, xy, vy, GOAL, 0.33, "robot_contact")[1] == ["collision"]
    t, xy, vy = _run([0.4] * 20 + [0.0] * 60)  # stands still at the goal: not a stall
    assert not classify(t, xy, vy, (0.4, 0.0), 0.33, "goal_reached")[0]


def test_label_reports_the_first_event_and_is_deterministic():
    # Oscillation completes at 1.5 s, the stall at ~4.5 s, then the budget runs out.
    vy = [0.2] * 10 + [-0.2] * 10 + [0.2] * 10 + [-0.2] * 10 + [0.0] * 140
    t, xy, vy = _run([0.4] * 50 + [0.0] * 60 + [0.4] * 70, vy=vy)
    t_ns = np.round(t * 1e9).astype(np.int64)
    label = label_natural_run(t_ns, xy, vy, goal_xy=GOAL, goal_tolerance_m=0.33, end_reason="time_budget")
    assert label["mppi_hard"] and label["mppi_hard_reason"] == "oscillation"
    assert label["mppi_hard_reasons"] == ["stall", "oscillation", "timeout"]
    assert label["mppi_hard_first_event_s"] < 2.0
    again = label_natural_run(t_ns.copy(), xy.copy(), vy.copy(), goal_xy=GOAL, goal_tolerance_m=0.33,
                              end_reason="time_budget")
    assert again == label
    t, xy, vy = _run([0.4] * 100)
    easy = label_natural_run(np.round(t * 1e9).astype(np.int64), xy, vy, goal_xy=(float(xy[-1, 0]), 0.0),
                             goal_tolerance_m=0.33, end_reason="goal_reached")
    assert not easy["mppi_hard"] and easy["mppi_hard_reason"] is None


def test_incremental_detector_matches_offline_classify():
    rng = np.random.default_rng(3)
    for _ in range(200):
        n = 120
        t = np.arange(n) * 0.05
        speed = np.where(rng.random(n - 1) < 0.3, 0.0, rng.uniform(0, 0.5, n - 1))
        xy = np.stack([np.concatenate([[0.0], np.cumsum(speed * 0.05)]), np.zeros(n)], axis=1)
        vy = rng.choice([-0.3, 0.0, 0.3], size=n - 1)
        hard, _, stats = classify(t, xy, vy, (10.0, 0.0), 0.3, "goal_reached")
        det = HardEventDetector(xy[0], (10.0, 0.0), 0.3)
        det.start(t[0])
        first = None
        for k in range(n - 1):
            det.command(t[k], vy[k])
            det.motion(t[k + 1], xy[k + 1])
            if det.events and first is None:
                first = list(det.events[0])
        assert hard is (first is not None) and stats["first_event"] == first
