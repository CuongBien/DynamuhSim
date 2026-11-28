"""Data-driven articulated multi-collider fitting from Quaternius character assets.

Every body-part collider dimension is derived directly from the compiled mesh
vertices, skinning weights, and bind-pose bone transforms of the character bundle
(no arbitrary hand-tuned radii).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

import numpy as np

from .human_animation import rotate
from .human_bundle import Character
from .human_skin import bind_pose

# 13 anatomical body segments covering 100% of Quaternius rig bones.
ANATOMICAL_SEGMENTS: tuple[tuple[str, str, tuple[str, ...], Literal["box", "capsule"]], ...] = (
    ("head", "Head", ("Neck", "Head", "Head_end"), "capsule"),
    ("torso", "Torso", ("Torso", "Shoulder.L", "Shoulder.R"), "box"),
    ("pelvis", "Hips", ("Body", "Hips", "Abdomen"), "box"),
    ("upper_arm_l", "UpperArm.L", ("UpperArm.L",), "capsule"),
    (
        "forearm_l",
        "LowerArm.L",
        (
            "LowerArm.L",
            "Palm.L",
            "MiddleHand.L",
            "Fingers.L",
            "Fingers.L_end",
            "Thumb1.L",
            "Thumb2.L",
            "Thumb2.L_end",
        ),
        "capsule",
    ),
    ("upper_arm_r", "UpperArm.R", ("UpperArm.R",), "capsule"),
    (
        "forearm_r",
        "LowerArm.R",
        (
            "LowerArm.R",
            "Palm.R",
            "MiddleHand.R",
            "Fingers.R",
            "Fingers.R_end",
            "Thumb1.R",
            "Thumb2.R",
            "Thumb2.R_end",
        ),
        "capsule",
    ),
    ("thigh_l", "UpperLeg.L", ("UpperLeg.L",), "capsule"),
    ("shin_l", "LowerLeg.L", ("LowerLeg.L", "LowerLeg.L_end"), "capsule"),
    ("foot_l", "Foot.L", ("Foot.L", "Foot.L_end"), "box"),
    ("thigh_r", "UpperLeg.R", ("UpperLeg.R",), "capsule"),
    ("shin_r", "LowerLeg.R", ("LowerLeg.R", "LowerLeg.R_end"), "capsule"),
    ("foot_r", "Foot.R", ("Foot.R", "Foot.R_end"), "box"),
)


@dataclass(frozen=True, slots=True)
class ArticulatedSegmentSpec:
    name: str
    bone_index: int
    bone_name: str
    geom_type: Literal["box", "capsule"]
    pos_local_m: tuple[float, float, float]
    size_m: tuple[float, float, float]
    fromto_local_m: tuple[float, float, float, float, float, float] | None
    vertex_count: int
    fit_rule: str


@dataclass(frozen=True, slots=True)
class ArticulatedHumanSpec:
    character_id: str
    segments: tuple[ArticulatedSegmentSpec, ...]
    total_vertices: int
    covered_vertices: int
    fit_method: str = "data_driven_dominant_bone_bind_frame_v1"


def fit_articulated_colliders(character: Character) -> ArticulatedHumanSpec:
    """Derive 13 anatomical box/capsule colliders directly from character mesh vertices."""
    bone_names: list[str] = list(character.metadata["bone_names"])
    bone_index = {name: idx for idx, name in enumerate(bone_names)}
    bind_pos, bind_quat = bind_pose(character)
    bind_quat_inv = bind_quat.copy()
    bind_quat_inv[:, 1:] *= -1.0

    all_verts = np.concatenate([part.vertices for part in character.parts], axis=0)
    all_weights = np.concatenate([part.weights for part in character.parts], axis=0)
    dominant_bone = np.argmax(all_weights, axis=1)

    segments: list[ArticulatedSegmentSpec] = []
    covered = 0

    for seg_name, anchor_name, member_bones, geom_type in ANATOMICAL_SEGMENTS:
        if anchor_name not in bone_index:
            raise ValueError(
                f"{character.identifier}: missing anchor bone {anchor_name!r}"
            )
        member_ids = [bone_index[b] for b in member_bones if b in bone_index]
        mask = np.isin(dominant_bone, member_ids)
        pts_world = all_verts[mask]
        if not len(pts_world):
            raise ValueError(
                f"{character.identifier}: segment {seg_name!r} matched 0 vertices"
            )
        covered += len(pts_world)
        ai = bone_index[anchor_name]
        # Express segment vertices in anchor bone's bind-pose local frame (+Y runs along bone).
        pts_local = rotate(bind_quat_inv[ai], pts_world - bind_pos[ai])

        if geom_type == "box":
            # Oriented box fitted directly to 2nd..98th percentile for torso/pelvis (excludes
            # seam vertices pulled by adjacent shoulder/hip skin weights) and 100% bounds for feet.
            if seg_name in ("foot_l", "foot_r"):
                lo = pts_local.min(axis=0)
                hi = pts_local.max(axis=0)
                rule = "exact_local_aabb_100pct"
            else:
                lo = np.percentile(pts_local, 2.0, axis=0)
                hi = np.percentile(pts_local, 98.0, axis=0)
                rule = "local_aabb_p02_p98_seam_trimmed"
            center = 0.5 * (lo + hi)
            half = np.maximum(0.5 * (hi - lo), 0.008)
            segments.append(
                ArticulatedSegmentSpec(
                    name=seg_name,
                    bone_index=ai,
                    bone_name=anchor_name,
                    geom_type="box",
                    pos_local_m=(float(center[0]), float(center[1]), float(center[2])),
                    size_m=(float(half[0]), float(half[1]), float(half[2])),
                    fromto_local_m=None,
                    vertex_count=len(pts_world),
                    fit_rule=rule,
                )
            )
        else:
            # Capsule aligned along the segment's 1st principal axis around its unbiased
            # p02..p98 bounding center (avoids vertex-density bias on face/hand meshes).
            lo = np.percentile(pts_local, 2.0, axis=0)
            hi = np.percentile(pts_local, 98.0, axis=0)
            center = 0.5 * (lo + hi)
            centered = pts_local - center[None, :]
            _, _, vt = np.linalg.svd(centered, full_matrices=False)
            axis = vt[0].astype(np.float64)
            if axis[1] < 0.0:
                axis = -axis
            proj = centered @ axis
            perp = centered - np.outer(proj, axis)
            radial = np.linalg.norm(perp, axis=1)
            radius = float(max(np.percentile(radial, 85.0), 0.015))
            t_lo = float(proj.min())
            t_hi = float(proj.max())
            p0_t = t_lo + radius
            p1_t = t_hi - radius
            if p1_t <= p0_t + 1e-4:
                mid_t = 0.5 * (t_lo + t_hi)
                p0_t = mid_t - 0.002
                p1_t = mid_t + 0.002
            p0 = center + p0_t * axis
            p1 = center + p1_t * axis
            mid = 0.5 * (p0 + p1)
            half_len = 0.5 * float(np.linalg.norm(p1 - p0))
            segments.append(
                ArticulatedSegmentSpec(
                    name=seg_name,
                    bone_index=ai,
                    bone_name=anchor_name,
                    geom_type="capsule",
                    pos_local_m=(float(mid[0]), float(mid[1]), float(mid[2])),
                    size_m=(radius, half_len, 0.0),
                    fromto_local_m=(
                        float(p0[0]),
                        float(p0[1]),
                        float(p0[2]),
                        float(p1[0]),
                        float(p1[1]),
                        float(p1[2]),
                    ),
                    vertex_count=len(pts_world),
                    fit_rule="pca_axis_capsule_p85_radius_unbiased_center",
                )
            )

    return ArticulatedHumanSpec(
        character_id=character.identifier,
        segments=tuple(segments),
        total_vertices=len(all_verts),
        covered_vertices=covered,
    )


def collider_geom_name(actor_id: str, segment_name: str) -> str:
    return f"hv/{actor_id}/col_{segment_name}"
