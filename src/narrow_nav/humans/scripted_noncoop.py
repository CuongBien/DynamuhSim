"""Non-cooperative straight-to-goal human for world-model training data.

The motion is the same point-to-point controller as ``ScriptedHumanBackend``: walk
straight from the current pose to the goal at a constant preferred speed and brake
only for the goal. The robot is never read, so the human does not slow down, side-step
or stop when the robot is in the way and keeps pushing along the line to the goal.

The backend exists as its own ID so that every episode records
``human_backend_id == "scripted_noncoop"``. That gives the offline labels a ground
truth for "this human did not yield", which the world model needs in order to learn
when a human is not interacting with the robot.
"""

from typing import Any

from .scripted import ScriptedHumanBackend


class ScriptedNonCooperativeHumanBackend(ScriptedHumanBackend):
    backend_id = "scripted_noncoop"
    backend_version = "1"
    # Ground-truth class of every human it drives. Only the dataset ground-truth channel
    # reads this; it never reaches the robot policy.
    reaction_class_gt = "NC"

    def actor_summary(self) -> dict[str, dict[str, Any]]:
        """Per-human ground-truth summary in the shape of the native cooperation actors.

        There is no pause, turn or delay: the human walks straight to the goal.
        """
        return {
            entity_id: {
                "reaction_class_gt": self.reaction_class_gt,
                "preferred_speed_mps": self._speed,
                "pause": None,
                "turn": None,
                "added_delay_ticks": 0,
                "hesitation_ticks": 0,
            }
            for entity_id in sorted(self._ids or ())
        }
