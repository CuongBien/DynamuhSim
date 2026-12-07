"""Quaternion sampling, speed-aware playback and externally positioned actors."""

from dataclasses import dataclass
from math import cos, isfinite, sin

import numpy as np


def normalize(quaternions):
    norms = np.linalg.norm(quaternions, axis=-1, keepdims=True)
    if not np.all(np.isfinite(norms) & (norms > 1e-12)):
        raise ValueError("invalid quaternion")
    return quaternions / norms


_CROSS_I = np.array([1, 2, 0])
_CROSS_J = np.array([2, 0, 1])


def _cross(a, b):
    """``np.cross`` of 3-vectors (broadcast), bit for bit (D-ENV C1, 2026-12-07).

    Component k is ``a[i] b[j] - a[j] b[i]`` with ``(i, j) = (1, 2), (2, 0), (0, 1)``: the same
    products and differences as numpy's implementation, without its per-call ``moveaxis``
    overhead, which was a third of an articulated episode's CPU time."""
    return a[..., _CROSS_I] * b[..., _CROSS_J] - a[..., _CROSS_J] * b[..., _CROSS_I]


def multiply(a, b):
    aw, av = a[..., :1], a[..., 1:]
    bw, bv = b[..., :1], b[..., 1:]
    return np.concatenate(
        (
            aw * bw - np.sum(av * bv, axis=-1, keepdims=True),
            aw * bv + bw * av + _cross(av, bv),
        ),
        axis=-1,
    )


def rotate(q, vector):
    uv = 2 * _cross(q[..., 1:], vector)
    return vector + q[..., :1] * uv + _cross(q[..., 1:], uv)


def slerp(a, b, fraction):
    """Shortest-arc SLERP for unit wxyz quaternions, including antipodes."""
    dot = np.sum(a * b, axis=-1, keepdims=True)
    b = np.where(dot < 0, -b, b)
    angle = np.arccos(np.clip(np.abs(dot), 0.0, 1.0))
    sine = np.sin(angle)
    linear = angle < 1e-5
    divisor = np.where(linear, 1.0, sine)
    left = np.where(linear, 1 - fraction, np.sin((1 - fraction) * angle) / divisor)
    right = np.where(linear, fraction, np.sin(fraction * angle) / divisor)
    return normalize(left * a + right * b)


def smoothstep(fraction):
    return fraction * fraction * (3 - 2 * fraction)


@dataclass(frozen=True)
class Clip:
    times: np.ndarray
    positions: np.ndarray
    rotations: np.ndarray
    loop: bool
    reference_speed_mps: float | None
    seam_blend_s: float = 0.12

    @property
    def duration(self):
        return float(self.times[-1])

    def sample(self, seconds):
        phase = (
            seconds % self.duration
            if self.loop
            else min(max(0, seconds), self.duration)
        )
        left = int(
            np.clip(
                np.searchsorted(self.times, phase, side="right") - 1,
                0,
                len(self.times) - 2,
            )
        )
        fraction = (phase - self.times[left]) / (
            self.times[left + 1] - self.times[left]
        )
        position = (1 - fraction) * self.positions[left] + fraction * self.positions[
            left + 1
        ]
        rotation = slerp(self.rotations[left], self.rotations[left + 1], fraction)
        seam = min(self.seam_blend_s, self.duration / 4)
        if self.loop and seam > 0 and phase > self.duration - seam:
            mix = smoothstep((phase - self.duration + seam) / seam)
            position = (1 - mix) * position + mix * self.positions[0]
            rotation = slerp(rotation, self.rotations[0], mix)
        return position, rotation


@dataclass(frozen=True)
class VisualPose:
    human_id: str
    root_xyz: tuple[float, float, float]
    heading: float
    bone_positions: np.ndarray
    bone_quaternions: np.ndarray


@dataclass
class _Actor:
    character: object
    clip_name: str | None = None
    phase: float = 0.0
    blend_age: float = 0.0
    blend_from: tuple[np.ndarray, np.ndarray] | None = None
    local_pose: tuple[np.ndarray, np.ndarray] | None = None


_STATES = {
    "idle",
    "walk",
    "slow_walk",
    "run",
    "turn",
    "walk_start",
    "walk_stop",
    "backward_walk",
}


def forward_kinematics(positions, quaternions, parents, levels, origin, heading):
    world_p = np.empty_like(positions, dtype=np.float64)
    world_q = np.empty_like(quaternions, dtype=np.float64)
    yaw = np.array([cos(heading / 2), 0.0, 0.0, sin(heading / 2)])
    root = levels[0]
    world_p[root] = rotate(yaw, positions[root]) + origin
    world_q[root] = multiply(yaw, quaternions[root])
    for indices in levels[1:]:
        p = parents[indices]
        world_p[indices] = world_p[p] + rotate(world_q[p], positions[indices])
        world_q[indices] = multiply(world_q[p], quaternions[indices])
    return world_p, normalize(world_q)


class HumanAnimator:
    """Stateful visual controller. All coordinates are metres/radians, Z up and +X forward."""

    def __init__(self, characters_by_id, transition_s=0.25):
        if not isfinite(transition_s) or transition_s < 0:
            raise ValueError("transition_s must be finite and nonnegative")
        self._actors = {
            actor_id: _Actor(character)
            for actor_id, character in characters_by_id.items()
        }
        self._transition_s = transition_s

    @property
    def transition_s(self) -> float:
        return self._transition_s

    def update(self, human_id, x, y, heading, speed, animation_state, dt):
        if not all(map(isfinite, (x, y, heading, speed, dt))) or min(speed, dt) < 0:
            raise ValueError(
                "pose and dt must be finite; speed and dt must be nonnegative"
            )
        if animation_state not in _STATES:
            raise ValueError(f"unsupported animation state {animation_state!r}")
        actor = self._actors[human_id]
        clips = actor.character.clips
        fallback = {
            "slow_walk": "walk",
            "walk_start": "walk",
            "walk_stop": "idle",
            "turn": "walk" if speed > 0.05 else "idle",
        }
        name = (
            animation_state
            if animation_state in clips
            else fallback.get(animation_state)
        )
        if name not in clips:
            raise ValueError(
                f"{actor.character.identifier}: missing animation {animation_state!r}"
            )
        clip = clips[name]
        if name != actor.clip_name:
            actor.blend_from = actor.local_pose
            actor.clip_name = name
            actor.phase = actor.blend_age = 0.0
        rate = (
            min(2.5, max(0.35, speed / clip.reference_speed_mps))
            if clip.reference_speed_mps
            else 1.0
        )
        actor.phase += dt * rate
        actor.blend_age += dt
        position, rotation = clip.sample(actor.phase)
        if actor.blend_from is not None and actor.blend_age < self._transition_s:
            mix = smoothstep(actor.blend_age / self._transition_s)
            before_p, before_q = actor.blend_from
            position = (1 - mix) * before_p + mix * position
            rotation = slerp(before_q, rotation, mix)
        else:
            actor.blend_from = None
        actor.local_pose = position, rotation
        origin = (x, y, 0.0)
        p, q = forward_kinematics(
            position,
            rotation,
            actor.character.parents,
            actor.character.levels,
            origin,
            heading,
        )
        return VisualPose(human_id, origin, heading, p, q)


# --- D13-PROD layer 1: upper-body twist over the walk clip ----------------------------------

# Spine then chest, each turned about the world vertical axis through its own joint. The
# shoulders, arms, neck and head are children of the chest and follow it; the pelvis and legs
# keep stepping along the travel direction. The split only shapes the skin around the waist:
# no collider is attached to Abdomen, and the torso box ends up turned by the full angle.
UPPER_BODY_TWIST_CHAIN = (("Abdomen", 0.5), ("Torso", 0.5))
# ``none`` (D13-PROD v3, release v1): a body yaw offset is not shown at all; v1 excludes the
# only variant that sets one (``step_slide_rotate``), so ``none`` makes any leak visible.
BODY_TWIST_MODES = ("whole_body", "upper_body", "none")
# HumanVisuals plays ``walk`` above this root speed and ``idle`` below it; ``run`` is never
# chosen by speed (only by an explicit clip override). The D13 wall margin follows this rule.
WALK_SPEED_THRESHOLD_MPS = 0.05


def _subtree_masks(parents: np.ndarray) -> list[np.ndarray]:
    n = len(parents)
    children: list[list[int]] = [[] for _ in range(n)]
    for index, parent in enumerate(parents):
        if parent >= 0:
            children[int(parent)].append(index)
    masks = []
    for root in range(n):
        mask = np.zeros(n, dtype=bool)
        stack = [root]
        while stack:
            node = stack.pop()
            mask[node] = True
            stack.extend(children[node])
        masks.append(mask)
    return masks


class UpperBodyTwist:
    """Turn the spine/chest subtree of a posed skeleton about the vertical axis.

    Works on world bone poses after forward kinematics, so it overlays any clip and keeps the
    clip's own playback, blending and root motion untouched. Deterministic and asset-free.
    """

    def __init__(self, bone_names, parents, chain=UPPER_BODY_TWIST_CHAIN) -> None:
        names = list(bone_names)
        masks = _subtree_masks(np.asarray(parents))
        total = 0.0
        self._chain = []
        for bone, weight in chain:
            if bone not in names:
                raise ValueError(f"upper-body twist bone {bone!r} is not in the rig")
            if not isfinite(weight) or weight < 0:
                raise ValueError("twist weights must be finite and nonnegative")
            index = names.index(bone)
            self._chain.append((index, float(weight), masks[index]))
            total += weight
        if abs(total - 1.0) > 1e-9:
            raise ValueError("upper-body twist weights must sum to 1")
        legs = [names.index(b) for b in ("UpperLeg.L", "UpperLeg.R", "Foot.L", "Foot.R") if b in names]
        if any(mask[legs].any() for _, _, mask in self._chain):
            raise ValueError("the twist chain must not contain the legs")
        self.twisted_mask = np.logical_or.reduce([mask for _, _, mask in self._chain])

    def apply(self, positions: np.ndarray, quaternions: np.ndarray, angle_rad: float):
        if not isfinite(angle_rad):
            raise ValueError("twist angle must be finite")
        if angle_rad == 0.0:
            return positions, quaternions
        p = np.array(positions, dtype=np.float64, copy=True)
        q = np.array(quaternions, dtype=np.float64, copy=True)
        for index, weight, mask in self._chain:
            if weight == 0.0:
                continue
            half = 0.5 * weight * angle_rad
            turn = np.array([cos(half), 0.0, 0.0, sin(half)])
            pivot = p[index].copy()
            p[mask] = rotate(turn, p[mask] - pivot) + pivot
            q[mask] = multiply(turn, q[mask])
        return p, normalize(q)


@dataclass
class TwistState:
    """Smoothed twist angle: a new target is reached with ``smoothstep`` over ``transition_s``."""

    current: float = 0.0
    start: float = 0.0
    target: float = 0.0
    age: float = 0.0

    def advance(self, target: float, dt: float, transition_s: float) -> float:
        if target != self.target:
            self.start, self.target, self.age = self.current, float(target), 0.0
        self.age += dt
        if transition_s <= 0.0 or self.age >= transition_s:
            self.current = self.target
        else:
            mix = smoothstep(self.age / transition_s)
            self.current = self.start + (self.target - self.start) * mix
        return self.current

    def snapshot(self):
        return (self.current, self.start, self.target, self.age)

    def restore(self, values) -> None:
        self.current, self.start, self.target, self.age = values


# --- D13-PROD layer 2: sidestep clip selector with hysteresis -------------------------------


@dataclass(frozen=True)
class SidestepThresholds:
    """Enter sidestep when lateral speed exceeds forward speed by ``enter_ratio`` and the speed
    is below ``enter_max_speed_mps``; leave it only past the looser exit bounds."""

    enter_ratio: float
    exit_ratio: float
    enter_max_speed_mps: float
    exit_max_speed_mps: float

    def __post_init__(self) -> None:
        values = (self.enter_ratio, self.exit_ratio, self.enter_max_speed_mps, self.exit_max_speed_mps)
        if not all(isfinite(v) and v > 0 for v in values):
            raise ValueError("sidestep thresholds must be finite and positive")
        if self.exit_ratio > self.enter_ratio or self.exit_max_speed_mps < self.enter_max_speed_mps:
            raise ValueError("exit bounds must be looser than enter bounds (hysteresis)")


class SidestepSelector:
    """Per-actor ``walk``/``sidestep`` choice from velocity in the actor's facing frame."""

    def __init__(self, thresholds: SidestepThresholds) -> None:
        self._t = thresholds
        self._active: dict[str, bool] = {}

    def select(self, actor_id: str, velocity_xy, facing_rad: float) -> str:
        vx, vy = float(velocity_xy[0]), float(velocity_xy[1])
        if not all(map(isfinite, (vx, vy, facing_rad))):
            raise ValueError("velocity and facing must be finite")
        forward = abs(cos(facing_rad) * vx + sin(facing_rad) * vy)
        lateral = abs(-sin(facing_rad) * vx + cos(facing_rad) * vy)
        speed = (vx * vx + vy * vy) ** 0.5
        active = self._active.get(actor_id, False)
        if active:
            active = lateral > self._t.exit_ratio * forward and speed < self._t.exit_max_speed_mps
        else:
            active = (
                speed > 0.0
                and lateral > self._t.enter_ratio * forward
                and speed < self._t.enter_max_speed_mps
            )
        self._active[actor_id] = active
        return "sidestep" if active else "walk"
