from dataclasses import replace

import pytest

from narrow_nav.core.metadata import SnapshotMetadata
from narrow_nav.core.protocols import HumanBackendConfig
from narrow_nav.core.states import HumanContext, HumanState
from narrow_nav.core.types import Point2D, Pose2D, Timestamp, Velocity2D
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.humans.scripted import ScriptedHumanBackend
from narrow_nav.humans.scripted_noncoop import ScriptedNonCooperativeHumanBackend

SETTINGS = HumanBackendConfig({"speed_mps": 1}, 100_000_000, 0.1, 1.5)


def _context(robot_pose, robot_velocity=None):
    stamp = SnapshotMetadata("fixture:0", 42, Timestamp(0, 0))
    human = HumanState(
        "human_a", Pose2D(0, 0, 0), Velocity2D(0, 0), Point2D(4, 0), stamp.timestamp
    )
    return HumanContext(
        stamp,
        "robot",
        robot_pose,
        robot_velocity or Velocity2D(0, 0),
        0.25,
        0.25,
        (human,),
    )


def _backend():
    backend = ScriptedNonCooperativeHumanBackend()
    backend.reset(SETTINGS, 42, ("human_a",))
    return backend


def test_registry_creates_noncooperative_backend_with_own_id():
    backend = create_human_backend("scripted_noncoop")
    assert isinstance(backend, ScriptedNonCooperativeHumanBackend)
    assert backend.backend_id == "scripted_noncoop"
    assert create_human_backend("scripted").backend_id == "scripted"


def test_noncooperative_matches_scripted_motion_to_goal():
    context = _context(Pose2D(-5, 3, 0))
    reference = ScriptedHumanBackend()
    reference.reset(SETTINGS, 42, ("human_a",))
    assert _backend().propose(context) == reference.propose(context)


def test_noncooperative_ignores_robot_standing_on_the_path():
    free = _backend().propose(_context(Pose2D(-5, 3, 0)))[0]
    blocked = _backend().propose(_context(Pose2D(0.6, 0, 0)))[0]
    head_on = _backend().propose(
        _context(Pose2D(1.0, 0, 3.14159), Velocity2D(-0.5, 0))
    )[0]
    assert free.velocity.linear_x == pytest.approx(1.0)
    assert blocked.velocity == free.velocity
    assert head_on.velocity == free.velocity


def test_noncooperative_keeps_pushing_until_goal_not_until_robot_gap():
    backend = _backend()
    context = _context(Pose2D(0.4, 0, 0))
    touching = replace(
        context,
        humans=(replace(context.humans[0], pose=Pose2D(0.2, 0, 0)),),
    )
    assert backend.propose(touching)[0].velocity.linear_x > 0
    at_goal = replace(
        context, humans=(replace(context.humans[0], pose=Pose2D(4, 0, 0)),)
    )
    assert backend.propose(at_goal)[0].velocity == Velocity2D(0, 0)


def test_actor_summary_labels_every_human_nc_with_no_schedule():
    backend = ScriptedNonCooperativeHumanBackend()
    assert backend.actor_summary() == {}
    backend.reset(SETTINGS, 42, ("human_a", "human_b"))
    assert backend.reaction_class_gt == "NC"
    assert backend.actor_summary() == {
        entity_id: {
            "reaction_class_gt": "NC",
            "preferred_speed_mps": 1.0,
            "pause": None,
            "turn": None,
            "added_delay_ticks": 0,
            "hesitation_ticks": 0,
        }
        for entity_id in ("human_a", "human_b")
    }
    assert not hasattr(ScriptedHumanBackend(), "reaction_class_gt")
