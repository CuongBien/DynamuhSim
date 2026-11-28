"""Bind visual bones to simulator-owned actor poses and time."""

from math import atan2

import mujoco
import numpy as np

from narrow_nav.visualization.human_animation import HumanAnimator
from narrow_nav.visualization.human_skin import SkinActor, bone_name


class HumanVisuals:
    def __init__(self, model: mujoco.MjModel, actors: tuple[SkinActor, ...]) -> None:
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

    def reset_animation(self) -> None:
        self._animator = HumanAnimator(
            {actor.actor_id: actor.character for actor, _, _ in self._actors}
        )

    def actor_bone_mocap_ids(self, actor_id: str) -> np.ndarray | None:
        entry = self._actor_by_id.get(actor_id)
        return None if entry is None else entry[2]

    def snapshot_actor_state(self, actor_id: str):
        if self._animator is None:
            return None
        actor = self._animator._actors.get(actor_id)
        if actor is None:
            return None
        return (
            actor.clip_name,
            actor.phase,
            actor.blend_age,
            actor.blend_from,
            actor.local_pose,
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
        ) = snapshot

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
        yaw = atan2(orientation[3], orientation[0]) + float(yaw_offset_rad)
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
                else ("walk" if speed_mps > 0.05 else "idle")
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
