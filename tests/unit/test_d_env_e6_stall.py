"""D-ENV E6 (researcher decision 2026-12-06): stall_onset anchors on synthetic velocities."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from narrow_nav.dataset.action_branching import (
    NaturalReferenceTrajectory,
    detect_interaction_events,
    load_action_branching_config,
)

ROOT = Path(__file__).resolve().parents[2]
DT = 50_000_000  # native 20 Hz
S = 1_000_000_000


@pytest.fixture(scope="module")
def cfg3():
    return load_action_branching_config(ROOT / "configs/dataset/action_branching_v3.yaml")


@pytest.fixture(scope="module")
def cfg2():
    return load_action_branching_config(ROOT / "configs/dataset/action_branching_v2.yaml")


def _ref(speeds: list[tuple[float, float]], *, human=None, seconds=12.0):
    """Robot on +x; ``speeds`` = [(until_s, speed_mps), ...]; optional human XY function."""
    n = int(seconds * S / DT) + 1
    t = np.arange(n, dtype=np.int64) * DT
    x = np.zeros(n)
    for k in range(1, n):
        ts = t[k] / S
        v = next(v for until, v in speeds if ts <= until + 1e-9)
        x[k] = x[k - 1] + v * DT / S
    robot = np.stack([x, np.zeros(n)], axis=1)
    hxy = np.array([[human(tk / S) if human else (50.0, 0.0)] for tk in t], dtype=np.float64)
    return NaturalReferenceTrajectory(
        time_ns=t, robot_xy=robot, human_ids=("human_01",), human_xy=hxy,
        terminal_time_ns=int(t[-1]), end_reason="test", status="terminated",
    )


def _detect(cfg, ref, **kw):
    return detect_interaction_events(
        ref, cfg.anchor_policy, min_prefix_history_ns=cfg.min_prefix_history_ns,
        grid_dt_ns=cfg.dataset_grid_dt_ns, **kw,
    )


def _stall_events(out):
    return [e for e in out["events"] if any(m["entity_id"] == "robot" for m in e.member_onsets)]


def test_anchor_when_the_one_second_stall_completes(cfg3):
    # Moves 3 s, stands still from 3.0 s: grid speeds at 3.1 ... 4.0 s are 0 -> anchor 4.0 s.
    out = _detect(cfg3, _ref([(3.0, 0.3), (5.0, 0.0), (12.0, 0.3)]))
    (event,) = _stall_events(out)
    assert event.early_anchor_time_ns == 4 * S
    assert event.late_anchor_time_ns is None  # a pure stall event has one anchor
    assert event.member_entity_ids == ()
    assert event.member_onsets[0]["trigger_rule"] == "stall_onset"


def test_no_anchor_while_arriving_at_the_goal(cfg3):
    ref = _ref([(3.0, 0.3), (12.0, 0.0)])
    goal = tuple(ref.robot_xy[-1])
    assert not _stall_events(_detect(cfg3, ref, goal_xy=goal, goal_tolerance_m=0.33154018))
    assert _stall_events(_detect(cfg3, ref))  # without the goal it would be a stall


def test_one_anchor_per_stall_and_rearm_after_two_seconds_of_motion(cfg3):
    # stall (3-5 s), move 1 s, stall (6-8 s): one anchor; move 2.5 s, stall again: second.
    ref = _ref([(3.0, 0.3), (5.0, 0.0), (6.0, 0.3), (8.0, 0.0), (10.5, 0.3), (13.0, 0.0)], seconds=13.0)
    anchors = [e.early_anchor_time_ns for e in _stall_events(_detect(cfg3, ref))]
    assert anchors == [4 * S, int(11.5 * S)]


def test_stall_from_reset_waits_for_the_history(cfg3):
    out = _detect(cfg3, _ref([(3.0, 0.0), (12.0, 0.3)]))
    (event,) = _stall_events(out)
    assert event.early_anchor_time_ns == 2 * S
    assert event.member_onsets[0]["trigger_rule"] == "stall_onset_at_min_history"
    short = _detect(cfg3, _ref([(1.5, 0.0), (12.0, 0.3)]))
    assert not _stall_events(short)
    assert short["stall_anchors"][0]["reason"] == "stall_insufficient_history"


def test_merge_with_an_approach_anchor_keeps_the_earlier(cfg3):
    # Robot stalls 3-6 s (anchor 4.0 s); the human crosses d <= 3 m while approaching at 4.5 s.
    human = lambda ts: (0.9 + 3.0 + 0.0 + (4.5 - ts) * 1.0 + 0.05, 0.0)
    out = _detect(cfg3, _ref([(3.0, 0.3), (6.0, 0.0), (12.0, 0.3)], human=human))
    (event,) = out["events"]
    assert event.early_anchor_time_ns == 4 * S
    assert event.member_entity_ids == ("human_01",)
    assert event.late_anchor_time_ns == 5 * S  # approach member keeps the late anchor
    # Approach well after the window: two events.
    far = lambda ts: (0.9 + 3.0 + (6.5 - ts) * 1.0 + 0.05, 0.0)
    assert len(_detect(cfg3, _ref([(3.0, 0.3), (6.0, 0.0), (12.0, 0.3)], human=far))["events"]) == 2


def test_profile_v2_is_unchanged(cfg2):
    out = _detect(cfg2, _ref([(3.0, 0.3), (5.0, 0.0), (12.0, 0.3)]))
    assert "stall_anchors" not in out and out["events"] == []


@pytest.fixture(scope="module")
def cfg4():
    return load_action_branching_config(ROOT / "configs/dataset/action_branching_v4.yaml")


def test_v4_stall_counts_only_after_half_a_metre_of_travel(cfg3, cfg4):
    # Standing still from reset for 5 s, then 0.3 m/s: v3 anchors the start-up stall at the
    # 2.0 s history mark, v4 ignores it (the robot has not travelled 0.5 m yet).
    ref = _ref([(5.0, 0.0), (12.0, 0.3)])
    assert len(_stall_events(_detect(cfg3, ref))) == 1
    assert _stall_events(_detect(cfg4, ref)) == []
    # A stall after 0.6 m of travel (2 s at 0.3 m/s) still anchors 1.0 s after it starts.
    later = _ref([(2.0, 0.3), (5.0, 0.0), (12.0, 0.3)])
    events = _stall_events(_detect(cfg4, later))
    assert [e.early_anchor_time_ns for e in events] == [3 * S]
    # 0.3 m travelled (1 s): the stall that follows does not count.
    short = _ref([(1.0, 0.3), (5.0, 0.0), (12.0, 0.3)])
    assert _stall_events(_detect(cfg4, short)) == []


def test_v4_merge_is_against_the_first_anchor_only(cfg4):
    # Stall anchor at 3.0 s, human A crosses at 3.8 s, human B at 4.5 s (grid times): A joins
    # the stall event, B starts a new one (1.5 s after the first anchor, although 0.7 s after A).
    base = _ref([(2.0, 0.3), (6.0, 0.0), (12.0, 0.3)])
    t = base.time_ns / S
    rx = base.robot_xy[:, 0]
    a = np.stack([rx + 3.0 + (3.75 - t) * 1.0 + 0.05, np.zeros_like(t)], axis=1)
    b = np.stack([rx + 3.0 + (4.45 - t) * 1.0 + 0.05, np.full_like(t, 0.0)], axis=1)
    ref = NaturalReferenceTrajectory(
        time_ns=base.time_ns, robot_xy=base.robot_xy, human_ids=("human_01", "human_02"),
        human_xy=np.stack([a, b], axis=1), terminal_time_ns=base.terminal_time_ns,
        end_reason="test", status="terminated",
    )
    events = _detect(cfg4, ref)["events"]
    assert [e.early_anchor_time_ns for e in events] == [3 * S, 45 * S // 10]
    assert events[0].member_entity_ids == ("human_01",)
    assert events[1].member_entity_ids == ("human_02",)


def test_v4_flags_near_duplicate_natural_and_stop(cfg4):
    from narrow_nav.dataset.action_branching import natural_stop_near_duplicate

    still = np.zeros((30, 3))
    moving = np.zeros((30, 3))
    moving[:, 0] = np.linspace(0.0, 0.3, 30)
    branches = [
        {"branch_name": "natural_closed_loop_mppi", "future_10hz": {"future_robot_pose_10hz": still + 0.01}},
        {"branch_name": "scripted_stop", "future_10hz": {"future_robot_pose_10hz": still}},
    ]
    threshold = cfg4.branch_set.near_duplicate_robot_deviation_m
    assert threshold == 0.05
    assert natural_stop_near_duplicate(branches, threshold)["flag"] is True
    branches[0]["future_10hz"]["future_robot_pose_10hz"] = moving
    out = natural_stop_near_duplicate(branches, threshold)
    assert out["flag"] is False and out["max_deviation_m"] == pytest.approx(0.3)
    assert cfg4.anchor_policy.stall.min_travel_m == 0.5
