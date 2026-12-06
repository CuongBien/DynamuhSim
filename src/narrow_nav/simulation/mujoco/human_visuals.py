"""Bind visual bones to simulator-owned actor poses and time."""

from math import atan2

import mujoco
import numpy as np

from narrow_nav.visualization.human_animation import (
    BODY_TWIST_MODES,
    WALK_SPEED_THRESHOLD_MPS,
    HumanAnimator,
    TwistState,
    UpperBodyTwist,
)
from narrow_nav.visualization.human_skin import SkinActor, bone_name


class HumanVisuals:
    """``body_twist_mode``: how a body yaw offset (``step_slide_rotate``) is shown.

    * ``whole_body`` (09.02R): the whole skeleton turns, legs included, while the root keeps
      moving along its velocity;
    * ``upper_body`` (D13-PROD v2): only spine/chest (with shoulders, arms, head) turn, the
      legs keep stepping along the travel direction; the angle is eased over the animator's
      ``transition_s`` instead of snapping;
    * ``none`` (D13-PROD v3): the offset is ignored and the skeleton keeps the travel heading.
    """

    def __init__(
        self,
        model: mujoco.MjModel,
        actors: tuple[SkinActor, ...],
        *,
        body_twist_mode: str = "whole_body",
    ) -> None:
        if body_twist_mode not in BODY_TWIST_MODES:
            raise ValueError(f"unsupported body_twist_mode {body_twist_mode!r}")
        self.body_twist_mode = body_twist_mode
        self._actors = tuple(
            (
                actor,
                model.body(actor.actor_id).id,
                np.array(
                    [
                        model.body(bone_name(actor.actor_id, i)).mocapid.item()
                        for i in range(len(actor.character.parents))
                    ],
                    dtype=np.intp,
                ),
            )
            for actor in actors
            if not actor.fixed
        )
        self._actor_by_id = {
            actor.actor_id: (actor, body_id, indices)
            for actor, body_id, indices in self._actors
        }
        if any(np.any(indices < 0) for _, _, indices in self._actors):
            raise ValueError("human skin bones must be mocap bodies")
        self._animator = None
        self._twisters: dict[str, UpperBodyTwist] = {}
        self._twist_state: dict[str, TwistState] = {}
        if body_twist_mode == "upper_body":
            by_character: dict[str, UpperBodyTwist] = {}
            for actor, _, _ in self._actors:
                ch = actor.character
                if ch.identifier not in by_character:
                    by_character[ch.identifier] = UpperBodyTwist(
                        ch.metadata["bone_names"], ch.parents
                    )
                self._twisters[actor.actor_id] = by_character[ch.identifier]
                self._twist_state[actor.actor_id] = TwistState()

    def reset_animation(self) -> None:
        self._animator = HumanAnimator(
            {actor.actor_id: actor.character for actor, _, _ in self._actors}
        )
        for state in self._twist_state.values():
            state.restore((0.0, 0.0, 0.0, 0.0))

    def twist_angle(self, actor_id: str) -> float:
        """Applied upper-body twist (radians); 0 outside ``upper_body`` mode."""
        state = self._twist_state.get(actor_id)
        return 0.0 if state is None else state.current

    def actor_bone_mocap_ids(self, actor_id: str) -> np.ndarray | None:
        entry = self._actor_by_id.get(actor_id)
        return None if entry is None else entry[2]

    def snapshot_actor_state(self, actor_id: str):
        if self._animator is None:
            return None
        actor = self._animator._actors.get(actor_id)
        if actor is None:
            return None
        twist = self._twist_state.get(actor_id)
        return (
            actor.clip_name,
            actor.phase,
            actor.blend_age,
            actor.blend_from,
            actor.local_pose,
            None if twist is None else twist.snapshot(),
        )

    def restore_actor_state(self, actor_id: str, snapshot) -> None:
        if self._animator is None or snapshot is None:
            return
        actor = self._animator._actors.get(actor_id)
        if actor is None:
            return
        (
            actor.clip_name,
            actor.phase,
            actor.blend_age,
            actor.blend_from,
            actor.local_pose,
            twist,
        ) = snapshot
        if twist is not None and actor_id in self._twist_state:
            self._twist_state[actor_id].restore(twist)

    def update_actor(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        actor_id: str,
        time_s: float,
        *,
        speed_mps: float | None = None,
        dt_s: float = 0.0,
        yaw_offset_rad: float = 0.0,
        clip_override: str | None = None,
        run_kinematics: bool = True,
    ) -> None:
        entry = self._actor_by_id.get(actor_id)
        if entry is None:
            return
        actor, body_id, indices = entry
        x, y = data.xpos[body_id, :2]
        orientation = data.xmat[body_id]
        twister = self._twisters.get(actor_id)
        yaw = atan2(orientation[3], orientation[0])
        if twister is None and self.body_twist_mode == "whole_body":
            yaw += float(yaw_offset_rad)
        if speed_mps is None or self._animator is None:
            if clip_override is not None and clip_override in actor.character.clips:
                from narrow_nav.visualization.human_animation import forward_kinematics

                pos_l, rot_l = actor.character.clips[clip_override].sample(
                    time_s + actor.idle_offset_s
                )
                positions, rotations = forward_kinematics(
                    pos_l,
                    rot_l,
                    actor.character.parents,
                    actor.character.levels,
                    (float(x), float(y), 0.0),
                    yaw,
                )
            else:
                positions, rotations = actor.sample_idle(x, y, yaw, time_s)
        else:
            state = (
                clip_override
                if clip_override is not None
                else ("walk" if speed_mps > WALK_SPEED_THRESHOLD_MPS else "idle")
            )
            pose = self._animator.update(
                actor.actor_id,
                x,
                y,
                yaw,
                speed_mps,
                state,
                dt_s,
            )
            positions, rotations = pose.bone_positions, pose.bone_quaternions
        if twister is not None:
            state = self._twist_state[actor_id]
            if speed_mps is None or self._animator is None:
                state.restore((float(yaw_offset_rad),) * 3 + (0.0,))
                angle = state.current
            else:
                angle = state.advance(
                    float(yaw_offset_rad), float(dt_s), self._animator.transition_s
                )
            positions, rotations = twister.apply(positions, rotations, angle)
        data.mocap_pos[indices] = positions
        data.mocap_quat[indices] = rotations
        if run_kinematics:
            mujoco.mj_kinematics(model, data)

    def update(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        time_s: float,
        *,
        speeds_mps: dict[str, float] | None = None,
        dt_s: float = 0.0,
        yaw_offsets_rad: dict[str, float] | None = None,
        clip_overrides: dict[str, str] | None = None,
    ) -> None:
        if not self._actors:
            return
        for actor, _, _ in self._actors:
            aid = actor.actor_id
            self.update_actor(
                model,
                data,
                aid,
                time_s,
                speed_mps=None if speeds_mps is None else speeds_mps[aid],
                dt_s=dt_s,
                yaw_offset_rad=0.0
                if not yaw_offsets_rad
                else float(yaw_offsets_rad.get(aid, 0.0)),
                clip_override=None
                if not clip_overrides
                else clip_overrides.get(aid),
                run_kinematics=False,
            )
        mujoco.mj_kinematics(model, data)
