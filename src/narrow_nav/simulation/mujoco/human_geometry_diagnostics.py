"""Diagnostic measurements, 3D overlays, and synchronized sensor/BEV rendering for TASK 09.02V.

All utilities here are strictly diagnostic and read-only with respect to physics,
human backends, collision detection, sensor pipelines, and P1-P5 schemas.
"""

from __future__ import annotations

import csv
import json
import os
import struct
import zlib
from dataclasses import asdict, dataclass
from math import atan2, cos, degrees, hypot, pi, radians, sin
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from narrow_nav.core.actions import RobotAction
from narrow_nav.core.types import Twist2D
from narrow_nav.dataset.cooperation import (
    build_cooperation_runtime_config,
    load_cooperation_config,
    resolve_cooperation_settings,
)
from narrow_nav.dataset.ground_truth import (
    extract_gt_tick,
    load_gt_primitives_config,
)
from narrow_nav.dataset.scenarios import compile_catalog
from narrow_nav.humans.registry import create_human_backend
from narrow_nav.simulation.configuration import compose_config
from narrow_nav.simulation.depth_config import DEPTH_SENSOR_ID
from narrow_nav.simulation.lidar_config import LIDAR_SENSOR_ID
from narrow_nav.simulation.lifecycle import SimulationLifecycle
from narrow_nav.simulation.mujoco.adapter import MuJoCoAdapter
from narrow_nav.simulation.mujoco.depth_camera import DepthCamera
from narrow_nav.simulation.mujoco.teleop_depth import colorize_depth
from narrow_nav.simulation.world_geometry import (
    Circle,
    Rectangle,
    RotatedRectangle,
    WorldCollision,
)
from narrow_nav.visualization.human_animation import forward_kinematics, rotate
from narrow_nav.visualization.human_bundle import Character, load_character
from narrow_nav.visualization.human_skin import bind_pose, bone_name

REPO_ROOT = Path(__file__).resolve().parents[4]
P1_PROFILE = REPO_ROOT / "configs/dataset/p1_provisional.yaml"
COOP_PROFILE = REPO_ROOT / "configs/dataset/cooperation_v1.yaml"
GT_PROFILE = REPO_ROOT / "configs/dataset/gt_primitives_v1.yaml"

VIEW_MODES = ("visual_only", "collision_only", "overlay")
ALL_VIEW_MODES = (
    "visual_only",
    "collision_only",
    "overlay",
    "baseline_cylinder",
    "articulated_only",
    "compare_a_vs_b",
)
CAMERA_PRESETS = ("perspective", "side", "top_down")
DIAGNOSTIC_YAW_DEGS = (0.0, 30.0, 45.0, 60.0, 90.0)
NATIVE_BACKENDS = ("orca", "sfm_jupedsim", "avm_jupedsim", "csm_jupedsim")

# Nominal Mecanum robot collision box half-extents from sim/mujoco/models/robots/mecanum_robot/robot.xml
_ROBOT_BOX_HX = 0.12
_ROBOT_BOX_HY = 0.10
_ROBOT_MAX_Z = 0.55  # chassis + LiDAR + camera housing top (~0.515 m)


def write_png_rgb(path: Path, rgb: np.ndarray) -> None:
    """Write a top-down uint8 (H, W, 3) RGB array as a valid PNG using stdlib zlib."""
    arr = np.ascontiguousarray(rgb, dtype=np.uint8)
    if arr.ndim != 3 or arr.shape[2] != 3:
        raise ValueError(f"expected (H, W, 3) RGB uint8 array, got {arr.shape}")
    height, width, _ = arr.shape
    raw = b"".join(b"\x00" + arr[y].tobytes() for y in range(height))

    def _chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack("!I", len(data)) + tag + data + struct.pack("!I", crc)

    ihdr = struct.pack("!IIBBBBB", width, height, 8, 2, 0, 0, 0)
    png = (
        b"\x89PNG\r\n\x1a\n"
        + _chunk(b"IHDR", ihdr)
        + _chunk(b"IDAT", zlib.compress(raw, level=6))
        + _chunk(b"IEND", b"")
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(png)


def _resize_nn(image: np.ndarray, out_h: int, out_w: int) -> np.ndarray:
    rows = (np.arange(out_h) * image.shape[0]) // out_h
    cols = (np.arange(out_w) * image.shape[1]) // out_w
    return image[rows[:, None], cols[None, :]].copy()


def _convex_hull_2d(points: np.ndarray) -> np.ndarray:
    """Andrew's monotone chain 2D convex hull returning CCW vertices (K, 2)."""
    pts = np.unique(np.round(points[:, :2], 6), axis=0)
    if len(pts) <= 2:
        return pts

    def cross(o: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
        return float((a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]))

    lower: list[np.ndarray] = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0.0:
            lower.pop()
        lower.append(p)
    upper: list[np.ndarray] = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0.0:
            upper.pop()
        upper.append(p)
    return np.asarray(lower[:-1] + upper[:-1], dtype=np.float64)


def _skin_character(
    character: Character,
    bone_positions: np.ndarray,
    bone_quaternions: np.ndarray,
    *,
    bind_pos: np.ndarray | None = None,
    bind_quat_inv: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute exact Linear Blend Skinning vertices, part indices, and dominant bone indices."""
    if bind_pos is None or bind_quat_inv is None:
        bp, bq = bind_pose(character)
        bq_inv = bq.copy()
        bq_inv[:, 1:] *= -1.0
    else:
        bp, bq_inv = bind_pos, bind_quat_inv

    verts_chunks: list[np.ndarray] = []
    part_chunks: list[np.ndarray] = []
    bone_chunks: list[np.ndarray] = []
    for part_idx, part in enumerate(character.parts):
        verts = part.vertices
        out = np.zeros_like(verts, dtype=np.float64)
        for bi in range(len(character.parents)):
            w = part.weights[:, bi]
            idx = np.flatnonzero(w > 0)
            if not len(idx):
                continue
            local = rotate(bq_inv[bi], verts[idx] - bp[bi])
            world = rotate(bone_quaternions[bi], local) + bone_positions[bi]
            out[idx] += w[idx, None] * world
        verts_chunks.append(out)
        part_chunks.append(np.full(len(verts), part_idx, dtype=np.int32))
        bone_chunks.append(np.argmax(part.weights, axis=1).astype(np.int32))
    return (
        np.concatenate(verts_chunks, axis=0),
        np.concatenate(part_chunks, axis=0),
        np.concatenate(bone_chunks, axis=0),
    )


def analyze_character_envelopes(
    repo_root: Path = REPO_ROOT,
    collider_radius_m: float = 0.25,
) -> dict[str, Any]:
    """Audit all keyframes of idle, walk, and run for casual_male and casual_female."""
    result: dict[str, Any] = {
        "schema_version": 1,
        "collider_radius_m": collider_radius_m,
        "characters": {},
    }
    for name in ("casual_male", "casual_female"):
        ch = load_character(repo_root / "sim/mujoco/assets/humans" / name)
        meta = ch.metadata
        bp, bq = bind_pose(ch)
        bq_inv = bq.copy()
        bq_inv[:, 1:] *= -1.0
        part_names = [p["name"] for p in meta["parts"]]
        bone_names = meta["bone_names"]

        bind_verts, _, _ = _skin_character(ch, bp, bq, bind_pos=bp, bind_quat_inv=bq_inv)
        clips_out: dict[str, Any] = {}
        for cname in ("idle", "walk", "run"):
            clip = ch.clips[cname]
            n_frames = len(clip.times)
            frame_records: list[dict[str, Any]] = []
            env_min_x = float("inf")
            env_max_x = float("-inf")
            env_min_y = float("inf")
            env_max_y = float("-inf")
            env_max_r = 0.0
            peak_frame: dict[str, Any] | None = None
            max_lat_frame: dict[str, Any] | None = None

            for fi in range(n_frames):
                wp, wq = forward_kinematics(
                    clip.positions[fi],
                    clip.rotations[fi],
                    ch.parents,
                    ch.levels,
                    (0.0, 0.0, 0.0),
                    0.0,
                )
                sv, p_arr, b_arr = _skin_character(
                    ch, wp, wq, bind_pos=bp, bind_quat_inv=bq_inv
                )
                radii = np.linalg.norm(sv[:, :2], axis=1)
                imax = int(np.argmax(radii))
                rmax = float(radii[imax])
                x_min, x_max = float(sv[:, 0].min()), float(sv[:, 0].max())
                y_min, y_max = float(sv[:, 1].min()), float(sv[:, 1].max())
                env_min_x = min(env_min_x, x_min)
                env_max_x = max(env_max_x, x_max)
                env_min_y = min(env_min_y, y_min)
                env_max_y = max(env_max_y, y_max)
                env_max_r = max(env_max_r, rmax)

                lidar_band = (sv[:, 2] >= 0.15) & (sv[:, 2] <= 0.25)
                lidar_r = float(radii[lidar_band].max()) if np.any(lidar_band) else 0.0
                rec = {
                    "frame_index": fi,
                    "time_s": float(clip.times[fi]),
                    "phase": float(clip.times[fi] / clip.duration),
                    "max_xy_radius_m": rmax,
                    "overhang_m": rmax - collider_radius_m,
                    "peak_vertex_xyz_m": [float(v) for v in sv[imax]],
                    "peak_part": part_names[int(p_arr[imax])],
                    "peak_bone": bone_names[int(b_arr[imax])],
                    "width_x_m": x_max - x_min,
                    "width_y_m": y_max - y_min,
                    "x_bounds_m": [x_min, x_max],
                    "y_bounds_m": [y_min, y_max],
                    "z_bounds_m": [float(sv[:, 2].min()), float(sv[:, 2].max())],
                    "max_xy_radius_at_lidar_z_m": lidar_r,
                }
                frame_records.append(rec)
                if peak_frame is None or rmax > peak_frame["max_xy_radius_m"]:
                    peak_frame = rec
                if max_lat_frame is None or rec["width_y_m"] > max_lat_frame["width_y_m"]:
                    max_lat_frame = rec

            # Bone breakdown at peak frame
            assert peak_frame is not None and max_lat_frame is not None
            fi_pk = peak_frame["frame_index"]
            wp, wq = forward_kinematics(
                clip.positions[fi_pk],
                clip.rotations[fi_pk],
                ch.parents,
                ch.levels,
                (0.0, 0.0, 0.0),
                0.0,
            )
            sv, p_arr, b_arr = _skin_character(
                ch, wp, wq, bind_pos=bp, bind_quat_inv=bq_inv
            )
            radii = np.linalg.norm(sv[:, :2], axis=1)
            over = radii > collider_radius_m
            bone_overhangs: list[dict[str, Any]] = []
            for bi in np.unique(b_arr[over]):
                mask = (b_arr == bi) & over
                idx_m = int(np.argmax(radii[mask]))
                pts = sv[mask]
                rs = radii[mask]
                parts_m = p_arr[mask]
                bone_overhangs.append(
                    {
                        "bone": bone_names[int(bi)],
                        "part": part_names[int(parts_m[idx_m])],
                        "max_xy_radius_m": float(rs[idx_m]),
                        "overhang_m": float(rs[idx_m] - collider_radius_m),
                        "xyz_m": [float(v) for v in pts[idx_m]],
                    }
                )
            bone_overhangs.sort(key=lambda d: -d["max_xy_radius_m"])

            root_xy_max = float(np.linalg.norm(clip.positions[:, 0, :2], axis=1).max())
            clips_out[cname] = {
                "num_keyframes": n_frames,
                "fps": float(meta["clips"][cname]["fps"]),
                "duration_s": float(clip.duration),
                "reference_speed_mps": clip.reference_speed_mps,
                "max_removed_xy_m": float(meta["clips"][cname]["max_removed_xy_m"]),
                "root_bone_max_xy_m": root_xy_max,
                "peak_overhang_frame": peak_frame,
                "max_lateral_width_frame": max_lat_frame,
                "peak_frame_top_overhanging_bones": bone_overhangs[:8],
                "temporal_envelope": {
                    "x_bounds_m": [env_min_x, env_max_x],
                    "y_bounds_m": [env_min_y, env_max_y],
                    "x_span_m": env_max_x - env_min_x,
                    "y_span_m": env_max_y - env_min_y,
                    "max_xy_radius_m": env_max_r,
                    "overhang_m": env_max_r - collider_radius_m,
                },
                "keyframes": frame_records,
            }

        result["characters"][name] = {
            "identifier": name,
            "manifest_height_m": float(meta["height_m"]),
            "metres_per_source_unit": float(meta["metres_per_source_unit"]),
            "source_facing": meta["source_facing"],
            "coordinates": meta["coordinates"],
            "bone_count": len(bone_names),
            "vertex_count": len(bind_verts),
            "parts": part_names,
            "bind_pose": {
                "x_bounds_m": [float(bind_verts[:, 0].min()), float(bind_verts[:, 0].max())],
                "y_bounds_m": [float(bind_verts[:, 1].min()), float(bind_verts[:, 1].max())],
                "z_bounds_m": [float(bind_verts[:, 2].min()), float(bind_verts[:, 2].max())],
                "height_m": float(np.ptp(bind_verts[:, 2])),
                "max_xy_radius_m": float(np.linalg.norm(bind_verts[:, :2], axis=1).max()),
            },
            "clips": clips_out,
        }
    return result


@dataclass(frozen=True, slots=True)
class DiagnosticMeasurement:
    simulation_time_s: float
    actor_id: str
    character_id: str
    animation_name: str
    animation_frame: int
    animation_phase: float
    human_pose: tuple[float, float, float]
    human_yaw_rad: float
    human_velocity: tuple[float, float]
    collider_radius_m: float
    collider_width_m: float
    visual_width_x_m: float
    visual_width_y_m: float
    visual_max_xy_radius_m: float
    visual_lateral_width_m: float
    visual_overhang_m: float
    clip_envelope_max_xy_radius_m: float
    robot_human_physical_clearance_m: float | None
    robot_human_visual_clearance_m: float | None
    robot_human_visual_clearance_z_band_m: float | None
    visual_clearance_method: str
    robot_human_contact: bool
    visual_wall_overlap: bool
    physical_wall_overlap: bool
    peak_overhang_bone: str
    peak_overhang_part: str
    diagnostic_yaw_override_deg: float | None
    robot_action_source: str

    def to_flat_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["human_x_m"], d["human_y_m"], d["human_pose_yaw_rad"] = self.human_pose
        d["human_vx_mps"], d["human_vy_mps"] = self.human_velocity
        return d


def _distance_points_to_oriented_box_2d(
    points_xy: np.ndarray,
    box_x: float,
    box_y: float,
    box_yaw: float,
    hx: float,
    hy: float,
) -> float:
    """Exact minimum signed Euclidean distance in XY from point set to oriented rectangle."""
    dx = points_xy[:, 0] - box_x
    dy = points_xy[:, 1] - box_y
    c, s = cos(box_yaw), sin(box_yaw)
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = np.abs(lx) - hx
    qy = np.abs(ly) - hy
    outside = np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0))
    inside = np.minimum(np.maximum(qx, qy), 0.0)
    return float(np.min(outside + inside))


def _points_overlap_walls(collision: WorldCollision, points_xy: np.ndarray) -> bool:
    wx = points_xy[:, 0]
    wy = points_xy[:, 1]
    for wall in collision.walls:
        if isinstance(wall, Rectangle):
            hit = (
                (wx >= wall.x_min)
                & (wx <= wall.x_max)
                & (wy >= wall.y_min)
                & (wy <= wall.y_max)
            )
        elif isinstance(wall, Circle):
            hit = (wx - wall.x) ** 2 + (wy - wall.y) ** 2 <= wall.radius_m**2
        elif isinstance(wall, RotatedRectangle):
            dx = wx - wall.x
            dy = wy - wall.y
            c, s = cos(wall.yaw), sin(wall.yaw)
            lx = c * dx + s * dy
            ly = -s * dx + c * dy
            r = wall.local
            hit = (lx >= r.x_min) & (lx <= r.x_max) & (ly >= r.y_min) & (ly <= r.y_max)
        else:
            continue
        if np.any(hit):
            return True
    return False


# ---------------------------------------------------------------------------
# 2D Diagnostic Panel Renderers (pure NumPy, zero external dependencies)
# ---------------------------------------------------------------------------


def _draw_line(
    img: np.ndarray,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    color: tuple[int, int, int],
) -> None:
    h, w, _ = img.shape
    steps = max(abs(x1 - x0), abs(y1 - y0), 1)
    xs = np.rint(np.linspace(x0, x1, steps + 1)).astype(np.int32)
    ys = np.rint(np.linspace(y0, y1, steps + 1)).astype(np.int32)
    mask = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
    img[ys[mask], xs[mask]] = color


def _draw_circle(
    img: np.ndarray,
    cx: int,
    cy: int,
    r: int,
    color: tuple[int, int, int],
    *,
    fill: bool = False,
) -> None:
    h, w, _ = img.shape
    if fill:
        yy, xx = np.ogrid[:h, :w]
        mask = (xx - cx) ** 2 + (yy - cy) ** 2 <= r * r
        img[mask] = color
        return
    angles = np.linspace(0.0, 2.0 * pi, max(36, 6 * r), endpoint=False)
    xs = np.rint(cx + r * np.cos(angles)).astype(np.int32)
    ys = np.rint(cy + r * np.sin(angles)).astype(np.int32)
    mask = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
    img[ys[mask], xs[mask]] = color


def render_lidar_panel_rgb(
    clean_ranges: np.ndarray | None,
    clean_valid: np.ndarray | None,
    observed_ranges: np.ndarray | None,
    observed_valid: np.ndarray | None,
    *,
    max_display_m: float = 5.0,
    size: int = 256,
) -> np.ndarray:
    """Render top-down polar 2D LiDAR comparison (+X up, +Y left; cyan=reference, orange=observed)."""
    img = np.full((size, size, 3), (18, 22, 28), dtype=np.uint8)
    cx = cy = size // 2
    scale = (size * 0.45) / max_display_m

    # Range rings (1 m, 2 m, 3 m, 4 m) and crosshairs
    for ring_m in range(1, int(max_display_m) + 1):
        _draw_circle(img, cx, cy, int(ring_m * scale), (45, 52, 64))
    _draw_line(img, cx, 4, cx, size - 5, (40, 46, 56))
    _draw_line(img, 4, cy, size - 5, cy, (40, 46, 56))

    # Draw clean rays first (cyan)
    if clean_ranges is not None and clean_valid is not None:
        n = len(clean_ranges)
        angles = np.arange(n, dtype=np.float64) * (2.0 * pi / n)
        for idx in range(0, n, 3):
            if clean_valid[idx]:
                r = min(float(clean_ranges[idx]), max_display_m)
                # +X up -> dy = -r*cos(a), +Y left -> dx = -r*sin(a)
                px = round(cx - r * sin(angles[idx]) * scale)
                py = round(cy - r * cos(angles[idx]) * scale)
                _draw_line(img, cx, cy, px, py, (26, 95, 115))
        for idx in range(n):
            if clean_valid[idx]:
                r = min(float(clean_ranges[idx]), max_display_m)
                px = round(cx - r * sin(angles[idx]) * scale)
                py = round(cy - r * cos(angles[idx]) * scale)
                if 1 <= px < size - 1 and 1 <= py < size - 1:
                    img[py - 1 : py + 2, px - 1 : px + 2] = (40, 225, 240)

    # Draw observed hits (bright orange)
    if observed_ranges is not None and observed_valid is not None:
        n = len(observed_ranges)
        angles = np.arange(n, dtype=np.float64) * (2.0 * pi / n)
        for idx in range(n):
            if observed_valid[idx]:
                r = min(float(observed_ranges[idx]), max_display_m)
                px = round(cx - r * sin(angles[idx]) * scale)
                py = round(cy - r * cos(angles[idx]) * scale)
                if 0 <= px < size and 0 <= py < size:
                    img[py, px] = (255, 165, 35)

    # Robot marker at center with +X heading arrow
    _draw_circle(img, cx, cy, max(3, int(0.18 * scale)), (60, 150, 255), fill=True)
    _draw_line(img, cx, cy, cx, max(4, cy - int(0.45 * scale)), (255, 255, 255))
    return img


def render_bev_panel_rgb(
    gt_bev: np.ndarray,
    qa_layers: dict[str, np.ndarray] | None = None,
    *,
    size: int = 256,
) -> np.ndarray:
    """Render multi-class 120x120 GT BEV occupancy (+X up, +Y left) with wall/obstacle/human colors."""
    h, w = gt_bev.shape
    grid_rgb = np.full((h, w, 3), (232, 236, 242), dtype=np.uint8)
    if qa_layers is not None:
        grid_rgb[qa_layers["out_of_floor_mask"]] = (34, 38, 46)
        grid_rgb[qa_layers["static_wall_occupancy"]] = (70, 92, 118)
        if "static_obstacle_occupancy" in qa_layers:
            grid_rgb[qa_layers["static_obstacle_occupancy"]] = (220, 155, 45)
        grid_rgb[qa_layers["dynamic_human_occupancy"]] = (235, 65, 48)
    else:
        grid_rgb[gt_bev == 1] = (70, 92, 118)
        grid_rgb[gt_bev == 2] = (220, 155, 45)
        grid_rgb[gt_bev == 3] = (235, 65, 48)

    # Orient so axis-0 (+X forward) points UP and axis-1 (+Y left) points LEFT:
    # row_img = (h - 1 - ix), col_img = (w - 1 - iy)
    oriented = grid_rgb[::-1, ::-1].copy()
    img = _resize_nn(oriented, size, size)
    cx = cy = size // 2
    # Subtle grid lines every 1 m (80/6 = 13.33 cells)
    step = size / 6.0
    for k in range(1, 6):
        p = round(k * step)
        img[p, :] = (img[p, :].astype(np.int32) * 4 + 120) // 5
        img[:, p] = (img[:, p].astype(np.int32) * 4 + 120) // 5
    # Robot footprint at anchor center
    r_px = max(3, round(0.18 * size / 6.0))
    _draw_circle(img, cx, cy, r_px, (35, 130, 255), fill=True)
    _draw_line(img, cx, cy, cx, max(2, cy - round(0.45 * size / 6.0)), (255, 255, 255))
    return img


def compose_view5_panel(
    main_rgb: np.ndarray,
    *,
    robot_rgb: np.ndarray | None,
    clean_depth_rgb: np.ndarray | None,
    observed_depth_rgb: np.ndarray | None,
    valid_mask_rgb: np.ndarray | None,
    lidar_rgb: np.ndarray | None,
    bev_rgb: np.ndarray | None,
) -> np.ndarray:
    """Compose View 5 synchronized diagnostic image: main 3D view + 6-tile right panel."""
    mh, mw, _ = main_rgb.shape
    tile_h = mh // 3
    tile_w = round(tile_h * 1.25)
    panel_w = 2 * tile_w + 12
    canvas = np.full((mh, mw + panel_w, 3), (20, 22, 26), dtype=np.uint8)
    canvas[:, :mw] = main_rgb

    tiles = [
        robot_rgb,
        clean_depth_rgb,
        observed_depth_rgb,
        valid_mask_rgb,
        lidar_rgb,
        bev_rgb,
    ]
    for idx, tile in enumerate(tiles):
        r, c = divmod(idx, 2)
        y0 = r * tile_h + 2
        x0 = mw + 4 + c * (tile_w + 4)
        th = min(tile_h - 4, mh - y0)
        tw = min(tile_w - 2, mw + panel_w - x0)
        if tile is None:
            canvas[y0 : y0 + th, x0 : x0 + tw] = (40, 42, 48)
        else:
            canvas[y0 : y0 + th, x0 : x0 + tw] = _resize_nn(tile, th, tw)
    return canvas


# ---------------------------------------------------------------------------
# 3D MuJoCo Diagnostic Overlay Injection (scene.geoms only — zero physics mutation)
# ---------------------------------------------------------------------------


def _add_scene_geom(
    scene: mujoco.MjvScene,
    geom_type: int,
    size: tuple[float, float, float],
    pos: tuple[float, float, float],
    mat: np.ndarray,
    rgba: tuple[float, float, float, float],
) -> None:
    if scene.ngeom >= scene.maxgeom:
        return
    mujoco.mjv_initGeom(
        scene.geoms[scene.ngeom],
        geom_type,
        np.asarray(size, dtype=np.float64),
        np.asarray(pos, dtype=np.float64),
        np.asarray(mat, dtype=np.float64).ravel(),
        np.asarray(rgba, dtype=np.float32),
    )
    scene.ngeom += 1


def _add_connector(
    scene: mujoco.MjvScene,
    geom_type: int,
    width: float,
    p0: tuple[float, float, float],
    p1: tuple[float, float, float],
    rgba: tuple[float, float, float, float],
) -> None:
    if scene.ngeom >= scene.maxgeom:
        return
    if hypot(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]) < 1e-6:
        return
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(
        geom,
        geom_type,
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.eye(3, dtype=np.float64).ravel(),
        np.asarray(rgba, dtype=np.float32),
    )
    mujoco.mjv_connector(
        geom,
        geom_type,
        width,
        np.asarray(p0, dtype=np.float64),
        np.asarray(p1, dtype=np.float64),
    )
    scene.ngeom += 1


def _add_ring(
    scene: mujoco.MjvScene,
    cx: float,
    cy: float,
    z: float,
    radius: float,
    rgba: tuple[float, float, float, float],
    *,
    segments: int = 32,
    width: float = 0.008,
) -> None:
    angles = np.linspace(0.0, 2.0 * pi, segments + 1)
    for i in range(segments):
        p0 = (cx + radius * cos(angles[i]), cy + radius * sin(angles[i]), z)
        p1 = (cx + radius * cos(angles[i + 1]), cy + radius * sin(angles[i + 1]), z)
        _add_connector(scene, mujoco.mjtGeom.mjGEOM_CAPSULE, width, p0, p1, rgba)


def _add_polygon(
    scene: mujoco.MjvScene,
    hull_xy: np.ndarray,
    z: float,
    rgba: tuple[float, float, float, float],
    *,
    width: float = 0.009,
) -> None:
    n = len(hull_xy)
    if n < 2:
        return
    for i in range(n):
        p0 = (float(hull_xy[i, 0]), float(hull_xy[i, 1]), z)
        p1 = (float(hull_xy[(i + 1) % n, 0]), float(hull_xy[(i + 1) % n, 1]), z)
        _add_connector(scene, mujoco.mjtGeom.mjGEOM_CAPSULE, width, p0, p1, rgba)


def configure_view_option(
    option: mujoco.MjvOption,
    view_mode: str,
    *,
    collider_mode: str = "fixed_cylinder",
) -> None:
    """Configure an isolated MjvOption for Visual, Fixed Cylinder, Articulated, or Overlay views."""
    articulated = collider_mode == "articulated"
    option.geomgroup[4] = 0
    if view_mode == "visual_only":
        option.geomgroup[3] = 0
        option.geomgroup[5] = 1
        option.flags[mujoco.mjtVisFlag.mjVIS_SKIN] = 1
        option.skingroup[0] = 1
    elif view_mode == "collision_only":
        option.geomgroup[3] = 1
        option.geomgroup[5] = 0
        option.flags[mujoco.mjtVisFlag.mjVIS_SKIN] = 0
        option.skingroup[0] = 0
    elif view_mode == "overlay":
        option.geomgroup[3] = 1 if articulated else 0
        option.geomgroup[5] = 1
        option.flags[mujoco.mjtVisFlag.mjVIS_SKIN] = 1
        option.skingroup[0] = 1
    elif view_mode == "baseline_cylinder":
        option.geomgroup[3] = 0 if articulated else 1
        option.geomgroup[4] = 1 if articulated else 0
        option.geomgroup[5] = 0
        option.flags[mujoco.mjtVisFlag.mjVIS_SKIN] = 0
        option.skingroup[0] = 0
    elif view_mode == "articulated_only":
        option.geomgroup[3] = 1
        option.geomgroup[4] = 0
        option.geomgroup[5] = 0
        option.flags[mujoco.mjtVisFlag.mjVIS_SKIN] = 0
        option.skingroup[0] = 0
    elif view_mode == "compare_a_vs_b":
        option.geomgroup[3] = 1 if articulated else 0
        option.geomgroup[4] = 0
        option.geomgroup[5] = 1
        option.flags[mujoco.mjtVisFlag.mjVIS_SKIN] = 1
        option.skingroup[0] = 1
    else:
        raise ValueError(f"unsupported view_mode {view_mode!r}")


def inject_diagnostic_overlays(
    scene: mujoco.MjvScene,
    *,
    view_mode: str,
    robot_pose: tuple[float, float, float],
    robot_radius_m: float,
    actors_overlay: list[dict[str, Any]],
    collider_mode: str = "fixed_cylinder",
    show_physical_footprint: bool = True,
    show_visual_footprint: bool = True,
    show_lidar_rays: bool = False,
    lidar_origin_world: tuple[float, float, float] | None = None,
    lidar_yaw_rad: float = 0.0,
    lidar_ranges: np.ndarray | None = None,
    lidar_valid: np.ndarray | None = None,
    has_contact: bool = False,
) -> int:
    """Append purely visual diagnostic geoms into MjvScene (never mutating MjModel/MjData)."""
    before = scene.ngeom
    ident = np.eye(3, dtype=np.float64)
    articulated = collider_mode == "articulated"

    # Robot physical footprint ring + heading
    if show_physical_footprint and view_mode in (
        "collision_only",
        "overlay",
        "baseline_cylinder",
        "articulated_only",
        "compare_a_vs_b",
    ):
        rx, ry, ryaw = robot_pose
        r_color = (1.0, 0.15, 0.15, 0.95) if has_contact else (0.18, 0.58, 1.0, 0.95)
        _add_ring(scene, rx, ry, 0.014, robot_radius_m, r_color, width=0.008)
        _add_connector(
            scene,
            mujoco.mjtGeom.mjGEOM_ARROW,
            0.012,
            (rx, ry, 0.12),
            (rx + 0.35 * cos(ryaw), ry + 0.35 * sin(ryaw), 0.12),
            (0.20, 0.70, 1.0, 0.95),
        )

    for info in actors_overlay:
        hx, hy, hyaw = info["pose"]
        vx, vy = info["velocity"]
        col_r = float(info["collider_radius_m"])
        col_h = float(info["collider_height_m"])

        # Translucent physical cylinder overlay in fixed_cylinder overlay or compare_a_vs_b
        if show_physical_footprint and (
            (view_mode == "overlay" and not articulated) or view_mode == "compare_a_vs_b"
        ):
            if view_mode == "compare_a_vs_b":
                cyl_rgba = (0.98, 0.62, 0.12, 0.22)
            else:
                cyl_rgba = (
                    (0.95, 0.18, 0.18, 0.36) if has_contact else (0.12, 0.85, 0.30, 0.28)
                )
            _add_scene_geom(
                scene,
                mujoco.mjtGeom.mjGEOM_CYLINDER,
                (col_r, col_h / 2.0, 0.0),
                (hx, hy, col_h / 2.0),
                ident,
                cyl_rgba,
            )

        # Physical footprint ring on floor + actor origin + heading + velocity
        if show_physical_footprint and view_mode in (
            "collision_only",
            "overlay",
            "baseline_cylinder",
            "articulated_only",
            "compare_a_vs_b",
        ):
            ring_color = (
                (0.98, 0.68, 0.15, 0.80)
                if (articulated and view_mode in ("overlay", "compare_a_vs_b"))
                else (0.08, 0.92, 0.28, 0.95)
            )
            _add_ring(scene, hx, hy, 0.012, col_r, ring_color, width=0.008)
            art_hull = info.get("articulated_hull_world_xy")
            if articulated and art_hull is not None and len(art_hull) >= 3:
                _add_polygon(
                    scene, art_hull, 0.022, (0.08, 0.94, 0.34, 0.98), width=0.010
                )
            _add_scene_geom(
                scene,
                mujoco.mjtGeom.mjGEOM_SPHERE,
                (0.025, 0.025, 0.025),
                (hx, hy, 0.025),
                ident,
                (0.98, 0.98, 0.98, 0.95),
            )
            _add_connector(
                scene,
                mujoco.mjtGeom.mjGEOM_ARROW,
                0.012,
                (hx, hy, 0.90),
                (hx + 0.45 * cos(hyaw), hy + 0.45 * sin(hyaw), 0.90),
                (0.20, 0.75, 1.0, 0.95),
            )
            speed = hypot(vx, vy)
            if speed > 0.02:
                _add_connector(
                    scene,
                    mujoco.mjtGeom.mjGEOM_ARROW,
                    0.012,
                    (hx, hy, 1.05),
                    (hx + 0.45 * vx, hy + 0.45 * vy, 1.05),
                    (0.85, 0.30, 0.95, 0.95),
                )

        # Visual projected convex hull + clip max envelope ring + overhang callout
        if show_visual_footprint and view_mode in ("visual_only", "overlay", "compare_a_vs_b"):
            hull_xy = info.get("visual_hull_world_xy")
            if hull_xy is not None and len(hull_xy) >= 3:
                _add_polygon(
                    scene, hull_xy, 0.018, (1.0, 0.28, 0.08, 0.95), width=0.009
                )
            clip_r = info.get("clip_envelope_max_xy_radius_m")
            if clip_r is not None and view_mode == "overlay" and not articulated:
                _add_ring(
                    scene, hx, hy, 0.007, float(clip_r), (1.0, 0.85, 0.12, 0.55), width=0.005
                )
            peak_xyz = info.get("peak_vertex_world_xyz")
            if (
                not articulated
                and peak_xyz is not None
                and info.get("visual_overhang_m", 0.0) > 0.0
            ):
                px, py, pz = peak_xyz
                _add_scene_geom(
                    scene,
                    mujoco.mjtGeom.mjGEOM_SPHERE,
                    (0.028, 0.028, 0.028),
                    (px, py, pz),
                    ident,
                    (1.0, 0.12, 0.12, 1.0),
                )
                _add_connector(
                    scene,
                    mujoco.mjtGeom.mjGEOM_CAPSULE,
                    0.008,
                    (hx, hy, pz),
                    (px, py, pz),
                    (1.0, 0.15, 0.15, 0.95),
                )

    # 3D LiDAR rays
    if (
        show_lidar_rays
        and lidar_origin_world is not None
        and lidar_ranges is not None
        and lidar_valid is not None
    ):
        ox, oy, oz = lidar_origin_world
        n = len(lidar_ranges)
        for idx in range(0, n, 4):
            if lidar_valid[idx]:
                ang = lidar_yaw_rad + idx * (2.0 * pi / n)
                r = float(lidar_ranges[idx])
                _add_connector(
                    scene,
                    mujoco.mjtGeom.mjGEOM_LINE,
                    0.003,
                    (ox, oy, oz),
                    (ox + r * cos(ang), oy + r * sin(ang), oz),
                    (0.05, 0.88, 0.95, 0.55),
                )

    return scene.ngeom - before


# ---------------------------------------------------------------------------
# Diagnostic Viewer Adapter & Unified Session (GUI + Offscreen + Tests)
# ---------------------------------------------------------------------------


class _DiagnosticAdapter(MuJoCoAdapter):
    """Official MuJoCoAdapter exposing read-only native handles for visualization."""

    def native_for_rendering(self) -> tuple[mujoco.MjModel, mujoco.MjData]:
        return self._native()

    def use_viewer_context(self, context: mujoco.MjrContext) -> None:
        self._depth_context = context


@dataclass(frozen=True, slots=True)
class PresetSpec:
    case_id: str
    title: str
    description: str
    p1_case_id: str | None
    backend_id: str | None
    robot_twist: tuple[float, float, float]
    robot_action_source: str
    isolated_human: bool = False
    corridor_width_m: float | None = None
    reaction_class: str = "H2"
    max_ticks: int = 120
    # "geometry_fixture": the P1 geometry the 09.02R/V and D13 fixtures were qualified on (P1
    # compiled without the D-ENV head-count/solvability rules, so no case is excluded or
    # widened). "production": the current D-ENV catalog (used by the p1sweep tooling).
    catalog: str = "geometry_fixture"


PRESET_CASES: dict[str, PresetSpec] = {
    "V01": PresetSpec(
        case_id="V01",
        title="Isolated Human (idle / walk / run / sidestep)",
        description="Single Quaternius human in open 6.0 m diagnostic bay to inspect bind pose, keyframes, and colliders.",
        p1_case_id=None,
        backend_id=None,
        robot_twist=(0.0, 0.0, 0.0),
        robot_action_source="stationary_diagnostic",
        isolated_human=True,
        corridor_width_m=6.0,
        max_ticks=60,
    ),
    "V02": PresetSpec(
        case_id="V02",
        title="Human Shoulder Rotation (0/30/45/60/90 deg)",
        description="Stationary human inspecting visual/articulated rotation vs yaw-invariant fixed cylinder.",
        p1_case_id=None,
        backend_id=None,
        robot_twist=(0.0, 0.0, 0.0),
        robot_action_source="stationary_diagnostic",
        isolated_human=True,
        corridor_width_m=6.0,
        max_ticks=40,
    ),
    "V03": PresetSpec(
        case_id="V03",
        title="Face-to-face Corridor 2.10 m",
        description="Accepted P1 case fa_head_on_w210 with native backend and scripted constant robot twist.",
        p1_case_id="fa_head_on_w210",
        backend_id="orca",
        robot_twist=(0.35, 0.0, 0.0),
        robot_action_source="scripted_constant_twist_not_mppi",
        corridor_width_m=2.10,
        max_ticks=140,
    ),
    "V04": PresetSpec(
        case_id="V04",
        title="Face-to-face Corridor 1.20 m",
        description="Accepted P1 case fa_head_on_w120 inspecting visual overlap vs physical contact.",
        p1_case_id="fa_head_on_w120",
        backend_id="orca",
        robot_twist=(0.35, 0.0, 0.0),
        robot_action_source="scripted_constant_twist_not_mppi",
        corridor_width_m=1.20,
        max_ticks=140,
    ),
    "V05": PresetSpec(
        case_id="V05",
        title="Face-to-face Corridor 0.90 m",
        description="Tight corridor fa_head_on_w090 inspecting passing feasibility, visual overlap, Depth vs LiDAR.",
        p1_case_id="fa_head_on_w090",
        backend_id="orca",
        robot_twist=(0.35, 0.0, 0.0),
        robot_action_source="scripted_constant_twist_not_mppi",
        corridor_width_m=0.90,
        max_ticks=140,
    ),
    "V06": PresetSpec(
        case_id="V06",
        title="Narrow Doorway 0.90 m",
        description="Accepted P1 case nd_doorway_wait_w090 observing deceleration, wait, passing, or deadlock.",
        p1_case_id="nd_doorway_wait_w090",
        backend_id="orca",
        robot_twist=(0.30, 0.0, 0.0),
        robot_action_source="scripted_constant_twist_not_mppi",
        corridor_width_m=0.90,
        max_ticks=160,
    ),
    "V07": PresetSpec(
        case_id="V07",
        title="Cross-backend Comparison (1.20 m)",
        description="Identical fa_head_on_w120 initial conditions across ORCA, SFM, AVM, and CSM V2 native backends.",
        p1_case_id="fa_head_on_w120",
        backend_id="orca",
        robot_twist=(0.35, 0.0, 0.0),
        robot_action_source="scripted_constant_twist_not_mppi",
        corridor_width_m=1.20,
        max_ticks=140,
    ),
}


_CATALOG_CACHE: dict[tuple[Path, str], dict[str, Any]] = {}


def _get_p1_catalog(repo_root: Path, kind: str = "production") -> dict[str, Any]:
    """P1 catalog for diagnostics: ``production`` (current D-ENV catalog; ``NARROW_NAV_P1_PROFILE``
    selects an alternative profile for widening trials) or ``geometry_fixture`` (the same P1
    profile without its ``d_env`` block)."""
    if kind not in ("production", "geometry_fixture"):
        raise ValueError(f"unknown diagnostics catalog {kind!r}")
    key = (repo_root.resolve(), kind)
    if key not in _CATALOG_CACHE:
        profile = repo_root / os.environ.get(
            "NARROW_NAV_P1_PROFILE", "configs/dataset/p1_provisional.yaml"
        )
        if kind == "geometry_fixture":
            import tempfile

            from omegaconf import OmegaConf

            settings = OmegaConf.load(profile)
            if "d_env" in settings:
                del settings["d_env"]
            with tempfile.TemporaryDirectory() as tmp:
                fixture = Path(tmp) / "p1_geometry_fixture.yaml"
                OmegaConf.save(settings, fixture)
                _CATALOG_CACHE[key] = compile_catalog(repo_root, fixture)
        else:
            _CATALOG_CACHE[key] = compile_catalog(repo_root, profile)
    return _CATALOG_CACHE[key]


def build_case_config(
    case_id: str,
    *,
    backend_override: str | None = None,
    enable_sensors: bool = True,
    human_visuals: str = "quaternius",
    collider_mode: str = "fixed_cylinder",
    terminate_on_contact: bool = False,
    seed: int = 90200,
    reaction_class: str | None = None,
    repo_root: Path = REPO_ROOT,
):
    """Build a resolved Hydra config for preset V01-V07 reusing accepted P1/09.02 assets."""
    if case_id not in PRESET_CASES:
        raise ValueError(f"unknown case_id {case_id!r}; expected one of {sorted(PRESET_CASES)}")
    spec = PRESET_CASES[case_id]
    sensor_overrides: list[str] = [
        f"simulation.human_visuals={human_visuals}",
        f"+simulation.human_collider_mode={collider_mode}",
    ]
    if enable_sensors:
        sensor_overrides.extend(
            [
                "sensors=d435i_lidar_p22",
                "simulation.observation_sensors=[depth,lidar]",
            ]
        )
    else:
        sensor_overrides.append("simulation.observation_sensors=[]")

    if spec.isolated_human:
        cfg = compose_config(
            repo_root / "configs",
            overrides=[
                "worlds=corridor",
                "worlds.width_m=6.0",
                "scenarios=head_on",
                "robots=mecanum_robot",
                "experiments=smoke",
                f"seed={seed}",
                f"experiments.terminate_on_contact={'true' if terminate_on_contact else 'false'}",
                "scenarios.robot.initial_pose=[-3.2,0.0,0.0]",
                "scenarios.robot.goal=[3.2,0.0]",
                "scenarios.humans=[{id:human_01,initial_pose:[0.0,0.0,0.0],goal:[3.0,0.0]}]",
                *sensor_overrides,
            ],
        )
        return cfg, None, spec

    backend_id = backend_override or spec.backend_id or "orca"
    if backend_id not in NATIVE_BACKENDS:
        raise ValueError(
            f"backend must be a verified native backend from {NATIVE_BACKENDS}, got {backend_id!r}"
        )
    catalog = _get_p1_catalog(repo_root, spec.catalog)
    coop_cfg = load_cooperation_config(repo_root / "configs/dataset/cooperation_v1.yaml")
    p1_case = next(c for c in catalog["cases"] if c["case_id"] == spec.p1_case_id)
    eff_rc = reaction_class or spec.reaction_class
    coop_block, _ = resolve_cooperation_settings(
        coop_cfg,
        p1_case,
        backend_id=backend_id,
        episode_seed=seed,
        reaction_classes=eff_rc,
        variants="steady",
    )
    from omegaconf import OmegaConf

    rt = build_cooperation_runtime_config(
        p1_case,
        backend_id=backend_id,
        episode_seed=seed,
        cooperation_block=coop_block,
        duration_ns=max(spec.max_ticks * 50_000_000 + 2_000_000_000, 12_000_000_000),
    )
    # Merge sensors & visual mode without mutating accepted P1 geometry or backend params.
    base_with_sensors = compose_config(
        repo_root / "configs",
        overrides=[
            "robots=mecanum_robot",
            *sensor_overrides,
        ],
    )
    rt_mut = OmegaConf.create(OmegaConf.to_container(rt, resolve=True))
    rt_mut.simulation.human_visuals = human_visuals
    rt_mut.simulation.human_collider_mode = collider_mode
    rt_mut.experiments.terminate_on_contact = terminate_on_contact
    if enable_sensors:
        rt_mut.sensors = OmegaConf.create(
            OmegaConf.to_container(base_with_sensors.sensors, resolve=True)
        )
        rt_mut.simulation.observation_sensors = ["depth", "lidar"]
    else:
        rt_mut.sensors = None
        rt_mut.simulation.observation_sensors = []
    OmegaConf.set_readonly(rt_mut, True)
    return rt_mut, backend_id, spec


class HumanGeometrySession:
    """Unified simulation + diagnostic measurement + offscreen/GUI render session."""

    def __init__(
        self,
        case_id: str,
        *,
        backend_override: str | None = None,
        enable_sensors: bool = True,
        human_visuals: str = "quaternius",
        collider_mode: str = "fixed_cylinder",
        terminate_on_contact: bool = False,
        seed: int = 90200,
        reaction_class: str | None = None,
        shared_context: mujoco.MjrContext | None = None,
        repo_root: Path = REPO_ROOT,
    ) -> None:
        self.repo_root = repo_root
        self.case_id = case_id
        self.enable_sensors = enable_sensors
        self.human_visuals = human_visuals
        self.collider_mode = collider_mode
        self.seed = seed
        self.gt_config = load_gt_primitives_config(
            repo_root / "configs/dataset/gt_primitives_v1.yaml"
        )
        self.config, self.backend_id, self.spec = build_case_config(
            case_id,
            backend_override=backend_override,
            enable_sensors=enable_sensors,
            human_visuals=human_visuals,
            collider_mode=collider_mode,
            terminate_on_contact=terminate_on_contact,
            seed=seed,
            reaction_class=reaction_class,
            repo_root=repo_root,
        )
        human_backend = (
            create_human_backend(self.backend_id) if self.backend_id is not None else None
        )
        self.adapter = _DiagnosticAdapter(human_motion_enabled=human_backend is not None)
        if shared_context is not None:
            self.adapter.use_viewer_context(shared_context)
        self.engine = SimulationLifecycle(self.adapter, human_backend=human_backend)
        self.engine.load(self.config)
        self.model, self.data = self.adapter.native_for_rendering()
        self.skin_actors = self.engine._loaded.world.skin_actors
        self._characters = {
            "casual_male": load_character(repo_root / "sim/mujoco/assets/humans/casual_male"),
            "casual_female": load_character(
                repo_root / "sim/mujoco/assets/humans/casual_female"
            ),
        }
        self._bind_cache = {}
        self._clip_max_r_cache: dict[tuple[str, str], float] = {}
        for cname, ch in self._characters.items():
            bp, bq = bind_pose(ch)
            bq_inv = bq.copy()
            bq_inv[:, 1:] *= -1.0
            self._bind_cache[cname] = (bp, bq_inv)
            for clip_name, clip in ch.clips.items():
                max_r = 0.0
                for fi in range(len(clip.times)):
                    wp, wq = forward_kinematics(
                        clip.positions[fi],
                        clip.rotations[fi],
                        ch.parents,
                        ch.levels,
                        (0.0, 0.0, 0.0),
                        0.0,
                    )
                    sv, _, _ = _skin_character(
                        ch, wp, wq, bind_pos=bp, bind_quat_inv=bq_inv
                    )
                    max_r = max(max_r, float(np.linalg.norm(sv[:, :2], axis=1).max()))
                self._clip_max_r_cache[(cname, clip_name)] = max_r

        # Diagnostic playback overrides (used ONLY for isolated V01/V02 inspection)
        self.active_character_name = "casual_male"
        self.active_animation_name = "walk" if self.spec.isolated_human else "auto"
        self.diagnostic_yaw_override_deg: float | None = None
        self.manual_clip_frame: int | None = None
        self.last_step_result = None
        self.last_observation = None
        self.last_contacts: tuple[Any, ...] = ()
        self._isolated_phase_s = 0.0

    def reset(self) -> None:
        self.last_observation = self.engine.reset(seed=self.seed)
        self.last_step_result = None
        self.last_contacts = ()
        self._isolated_phase_s = 0.0
        if self.spec.isolated_human:
            self.apply_isolated_pose()

    def set_isolated_character(self, character_name: str) -> None:
        """Reload isolated V01/V02 scene with selected male/female Quaternius character."""
        if character_name not in self._characters:
            raise ValueError(f"unknown character {character_name!r}")
        self.active_character_name = character_name
        if not self.spec.isolated_human:
            return
        # Re-skin actor 0 by placing the chosen character as actor index 0/1:
        # In world_builder._skin_actors, index 0 is casual_male and index 1 is casual_female.
        # For V01/V02 we load the exact character directly for visual inspection without mutating production code.
        ch = self._characters[character_name]
        from xml.etree import ElementTree as ET

        from narrow_nav.visualization.human_skin import SkinActor, append_visuals

        built = self.engine._loaded.world
        root = ET.fromstring(built.mjcf)
        # Strip previous hv/ bodies, materials, skins
        worldbody = root.find("worldbody")
        for b in list(worldbody.findall("body")):
            if b.get("name", "").startswith("hv/"):
                worldbody.remove(b)
        deformable = root.find("deformable")
        if deformable is not None:
            root.remove(deformable)
        asset_el = root.find("asset")
        if asset_el is not None:
            for item in list(asset_el):
                if item.get("name", "").startswith(("hv_material_", "hv_texture_")):
                    asset_el.remove(item)
        spawn = built.scene.humans[0]
        skin_actor = SkinActor(
            spawn.entity_id,
            ch,
            (spawn.pose.x, spawn.pose.y, spawn.pose.yaw),
            fixed=False,
        )
        assets = append_visuals(
            root,
            {skin_actor.actor_id: ch},
            initial_poses={skin_actor.actor_id: skin_actor.initial_bones()},
            articulated_colliders=(built.human_collider_mode == "articulated"),
        )
        from dataclasses import replace

        new_world = replace(
            built,
            mjcf=ET.tostring(root, encoding="unicode"),
            skin_actors=(skin_actor,),
            visual_assets=tuple(assets.items()),
        )
        self.engine._loaded = replace(self.engine._loaded, world=new_world)
        self.adapter.load(new_world, self.engine._loaded.drive)
        self.model, self.data = self.adapter.native_for_rendering()
        self.skin_actors = new_world.skin_actors
        self.reset()

    def apply_isolated_pose(self) -> None:
        """Set isolated human animation frame/phase and diagnostic yaw override (V01/V02 only)."""
        if not self.spec.isolated_human or not self.skin_actors:
            return
        actor = self.skin_actors[0]
        ch = actor.character
        sidestep = self.active_animation_name == "sidestep"
        clip_name = (
            "walk"
            if sidestep
            else (
                self.active_animation_name
                if self.active_animation_name in ch.clips
                else "idle"
            )
        )
        clip = ch.clips[clip_name]
        if self.manual_clip_frame is not None:
            fi = self.manual_clip_frame % len(clip.times)
            lp, lq = clip.positions[fi], clip.rotations[fi]
        else:
            lp, lq = clip.sample(self._isolated_phase_s)

        body_id = self.model.body(actor.actor_id).id
        mocap_id = int(self.model.body_mocapid[body_id])
        base_x = float(self.engine._loaded.world.scene.humans[0].pose.x)
        base_y = float(self.engine._loaded.world.scene.humans[0].pose.y)
        hx = base_x
        hy = base_y + (0.30 * sin(2.0 * pi * self._isolated_phase_s / 2.4) if sidestep else 0.0)
        yaw = (
            radians(self.diagnostic_yaw_override_deg)
            if self.diagnostic_yaw_override_deg is not None
            else (pi / 2.0 if sidestep else 0.0)
        )
        self.data.mocap_pos[mocap_id] = (hx, hy, 0.0)
        self.data.mocap_quat[mocap_id] = (cos(yaw / 2.0), 0.0, 0.0, sin(yaw / 2.0))

        wp, wq = forward_kinematics(lp, lq, ch.parents, ch.levels, (hx, hy, 0.0), yaw)
        bone_mocaps = np.array(
            [
                int(self.model.body(bone_name(actor.actor_id, i)).mocapid.item())
                for i in range(len(ch.parents))
            ],
            dtype=np.intp,
        )
        self.data.mocap_pos[bone_mocaps] = wp
        self.data.mocap_quat[bone_mocaps] = wq
        mujoco.mj_kinematics(self.model, self.data)

    def jump_to_peak_overhang_frame(self) -> int:
        """Jump isolated V01/V02 actor directly to the exact keyframe of max visual overhang."""
        if not self.skin_actors:
            return 0
        ch = self.skin_actors[0].character
        clip_name = (
            self.active_animation_name
            if self.active_animation_name in ch.clips
            else "walk"
        )
        clip = ch.clips[clip_name]
        bp, bq_inv = self._bind_cache[ch.identifier]
        best_fi, best_r = 0, -1.0
        for fi in range(len(clip.times)):
            wp, wq = forward_kinematics(
                clip.positions[fi],
                clip.rotations[fi],
                ch.parents,
                ch.levels,
                (0.0, 0.0, 0.0),
                0.0,
            )
            sv, _, _ = _skin_character(ch, wp, wq, bind_pos=bp, bind_quat_inv=bq_inv)
            r = float(np.linalg.norm(sv[:, :2], axis=1).max())
            if r > best_r:
                best_r = r
                best_fi = fi
        self.manual_clip_frame = best_fi
        self._isolated_phase_s = float(clip.times[best_fi])
        if self.spec.isolated_human:
            self.apply_isolated_pose()
        return best_fi

    def step(self) -> Any:
        """Advance simulation by one official control tick (or one animation step on V01/V02)."""
        if self.spec.isolated_human:
            self.manual_clip_frame = None
            self._isolated_phase_s += 0.05
            self.apply_isolated_pose()
            return None
        truth = self.engine.get_ground_truth()
        action = RobotAction(
            truth.robot.entity_id,
            Twist2D(*self.spec.robot_twist),
            truth.stamp.timestamp,
        )
        res = self.engine.step(action)
        self.last_step_result = res
        self.last_observation = res.observation
        self.last_contacts = res.contacts
        return res

    def current_measurements_and_overlays(
        self,
    ) -> tuple[list[DiagnosticMeasurement], list[dict[str, Any]]]:
        """Extract synchronized per-actor diagnostic measurements and 3D overlay geometry."""
        truth = self.engine.get_ground_truth()
        collision = self.engine._loaded.collision
        clearance = self.engine.get_clearance()
        robot_pose = (truth.robot.pose.x, truth.robot.pose.y, truth.robot.pose.yaw)
        sim_time_s = (
            self._isolated_phase_s
            if self.spec.isolated_human
            else truth.stamp.timestamp.time_s
        )
        skin_by_id = {actor.actor_id: actor for actor in self.skin_actors}

        measurements: list[DiagnosticMeasurement] = []
        overlays: list[dict[str, Any]] = []

        for human in truth.humans:
            aid = human.entity_id
            col_geom = self.model.geom(f"{aid}/collision")
            col_r = float(col_geom.size[0])
            col_h = float(2.0 * col_geom.size[1])
            body_id = self.model.body(aid).id
            hx = float(self.data.xpos[body_id, 0])
            hy = float(self.data.xpos[body_id, 1])
            xmat = self.data.xmat[body_id]
            hyaw = atan2(float(xmat[3]), float(xmat[0]))
            hvx, hvy = human.velocity.linear_x, human.velocity.linear_y

            skin_actor = skin_by_id.get(aid)
            if skin_actor is not None:
                ch = skin_actor.character
                bp, bq_inv = self._bind_cache[ch.identifier]
                bone_mocaps = np.array(
                    [
                        int(self.model.body(bone_name(aid, i)).mocapid.item())
                        for i in range(len(ch.parents))
                    ],
                    dtype=np.intp,
                )
                bone_pos = self.data.mocap_pos[bone_mocaps]
                bone_quat = self.data.mocap_quat[bone_mocaps]
                world_verts, p_arr, b_arr = _skin_character(
                    ch, bone_pos, bone_quat, bind_pos=bp, bind_quat_inv=bq_inv
                )
                # Express in actor local frame (+X heading, +Y left)
                rel_xy = world_verts[:, :2] - np.array([hx, hy])
                c, s = cos(hyaw), sin(hyaw)
                loc_x = c * rel_xy[:, 0] + s * rel_xy[:, 1]
                loc_y = -s * rel_xy[:, 0] + c * rel_xy[:, 1]
                radii = np.hypot(loc_x, loc_y)
                imax = int(np.argmax(radii))
                vis_max_r = float(radii[imax])
                vis_wx = float(np.ptp(loc_x))
                vis_wy = float(np.ptp(loc_y))
                peak_xyz_world = tuple(float(v) for v in world_verts[imax])
                peak_bone = ch.metadata["bone_names"][int(b_arr[imax])]
                peak_part = ch.metadata["parts"][int(p_arr[imax])]["name"]
                hull_xy = _convex_hull_2d(world_verts[:, :2])

                # Determine active clip name, frame index, and phase
                if self.spec.isolated_human:
                    anim_name = (
                        self.active_animation_name
                        if self.active_animation_name in ch.clips
                        else "idle"
                    )
                    clip = ch.clips[anim_name]
                    if self.manual_clip_frame is not None:
                        anim_frame = self.manual_clip_frame % len(clip.times)
                        anim_phase = float(clip.times[anim_frame] / clip.duration)
                    else:
                        phase_s = self._isolated_phase_s % clip.duration
                        anim_frame = int(
                            np.clip(
                                np.searchsorted(clip.times, phase_s, side="right") - 1,
                                0,
                                len(clip.times) - 1,
                            )
                        )
                        anim_phase = float(phase_s / clip.duration)
                else:
                    anim_obj = getattr(self.adapter._visuals, "_animator", None)
                    if anim_obj is not None and aid in anim_obj._actors:
                        st = anim_obj._actors[aid]
                        anim_name = st.clip_name or "idle"
                        clip = ch.clips[anim_name]
                        phase_s = st.phase % clip.duration
                        anim_frame = int(
                            np.clip(
                                np.searchsorted(clip.times, phase_s, side="right") - 1,
                                0,
                                len(clip.times) - 1,
                            )
                        )
                        anim_phase = float(phase_s / clip.duration)
                    else:
                        anim_name = "idle"
                        clip = ch.clips["idle"]
                        phase_s = sim_time_s % clip.duration
                        anim_frame = int(
                            np.clip(
                                np.searchsorted(clip.times, phase_s, side="right") - 1,
                                0,
                                len(clip.times) - 1,
                            )
                        )
                        anim_phase = float(phase_s / clip.duration)

                clip_env_r = self._clip_max_r_cache[(ch.identifier, anim_name)]
                char_id = ch.identifier
                vis_clr_all = _distance_points_to_oriented_box_2d(
                    world_verts[:, :2],
                    robot_pose[0],
                    robot_pose[1],
                    robot_pose[2],
                    _ROBOT_BOX_HX,
                    _ROBOT_BOX_HY,
                )
                z_band = world_verts[:, 2] <= _ROBOT_MAX_Z
                vis_clr_z = (
                    _distance_points_to_oriented_box_2d(
                        world_verts[z_band, :2],
                        robot_pose[0],
                        robot_pose[1],
                        robot_pose[2],
                        _ROBOT_BOX_HX,
                        _ROBOT_BOX_HY,
                    )
                    if np.any(z_band)
                    else None
                )
                vis_wall_ov = _points_overlap_walls(collision, world_verts[:, :2])
                clr_method = "EXACT_XY_SKIN_VERTICES_TO_ROBOT_CHASSIS_BOX_2D"
            else:
                # Proxy visual cylinder (r=0.20 m)
                vis_geom = self.model.geom(f"{aid}/visual")
                vr = float(vis_geom.size[0])
                vis_max_r = vr
                vis_wx = vis_wy = 2.0 * vr
                clip_env_r = vr
                char_id = "proxy_cylinder"
                anim_name = "proxy_static"
                anim_frame = 0
                anim_phase = 0.0
                peak_xyz_world = None
                peak_bone = "proxy_visual"
                peak_part = "proxy_cylinder"
                hull_xy = None
                vis_clr_all = (
                    hypot(hx - robot_pose[0], hy - robot_pose[1])
                    - vr
                    - float(self.config.robots.radius_m)
                )
                vis_clr_z = vis_clr_all
                vis_wall_ov = not collision.contains(hx, hy, vr)
                clr_method = "PROXY_CYLINDER_TO_ROBOT_GUARD_RADIUS"

            rh_contact = any(
                c.kind == "robot_human" and aid in (c.first_id, c.second_id)
                for c in self.last_contacts
            )
            phys_wall_ov = (
                clearance.human_wall_m is not None and clearance.human_wall_m < -1e-6
            )
            articulated_hull = None
            eff_collider_width = 2.0 * col_r
            if self.collider_mode == "articulated":
                lat_map = self.adapter.measure_human_lateral_widths((0.0, 1.0))
                if aid in lat_map:
                    eff_collider_width = float(lat_map[aid]["width_m"])
                # Sample XY outline points of all active articulated collider primitives for 3D floor overlay
                prims = [
                    p
                    for p in self.adapter.export_human_collider_primitives()
                    if p["actor_id"] == aid
                ]
                pts_2d: list[np.ndarray] = []
                for p in prims:
                    pos = np.asarray(p["pos"], dtype=np.float64)
                    mat = np.asarray(p["mat"], dtype=np.float64)
                    sz = np.asarray(p["size"], dtype=np.float64)
                    if p["type"] == "box":
                        signs = np.array(
                            [
                                (sx, sy, sz_i)
                                for sx in (-1.0, 1.0)
                                for sy in (-1.0, 1.0)
                                for sz_i in (-1.0, 1.0)
                            ],
                            dtype=np.float64,
                        )
                        corners = (signs * sz[None, :]) @ mat.T + pos[None, :]
                        pts_2d.append(corners[:, :2])
                    elif p["type"] == "capsule":
                        r_c, hl = float(sz[0]), float(sz[1])
                        axis = mat[:, 2] * hl
                        ang = np.linspace(0.0, 2.0 * pi, 12, endpoint=False)
                        ring = np.column_stack((np.cos(ang) * r_c, np.sin(ang) * r_c))
                        pts_2d.append((pos - axis)[:2][None, :] + ring)
                        pts_2d.append((pos + axis)[:2][None, :] + ring)
                if pts_2d:
                    articulated_hull = _convex_hull_2d(np.concatenate(pts_2d, axis=0))

            meas = DiagnosticMeasurement(
                simulation_time_s=sim_time_s,
                actor_id=aid,
                character_id=char_id,
                animation_name=anim_name,
                animation_frame=anim_frame,
                animation_phase=anim_phase,
                human_pose=(hx, hy, hyaw),
                human_yaw_rad=hyaw,
                human_velocity=(hvx, hvy),
                collider_radius_m=col_r,
                collider_width_m=eff_collider_width,
                visual_width_x_m=vis_wx,
                visual_width_y_m=vis_wy,
                visual_max_xy_radius_m=vis_max_r,
                visual_lateral_width_m=vis_wy,
                visual_overhang_m=vis_max_r - col_r,
                clip_envelope_max_xy_radius_m=clip_env_r,
                robot_human_physical_clearance_m=clearance.robot_human_m,
                robot_human_visual_clearance_m=vis_clr_all,
                robot_human_visual_clearance_z_band_m=vis_clr_z,
                visual_clearance_method=clr_method,
                robot_human_contact=rh_contact,
                visual_wall_overlap=vis_wall_ov,
                physical_wall_overlap=phys_wall_ov,
                peak_overhang_bone=peak_bone,
                peak_overhang_part=peak_part,
                diagnostic_yaw_override_deg=self.diagnostic_yaw_override_deg,
                robot_action_source=self.spec.robot_action_source,
            )
            measurements.append(meas)
            overlays.append(
                {
                    "actor_id": aid,
                    "pose": (hx, hy, hyaw),
                    "velocity": (hvx, hvy),
                    "collider_radius_m": col_r,
                    "collider_height_m": col_h,
                    "visual_hull_world_xy": hull_xy,
                    "articulated_hull_world_xy": articulated_hull,
                    "clip_envelope_max_xy_radius_m": clip_env_r,
                    "peak_vertex_world_xyz": peak_xyz_world,
                    "visual_overhang_m": vis_max_r - col_r,
                }
            )
        return measurements, overlays

    def synchronized_sensor_and_bev_bundle(
        self,
        context: mujoco.MjrContext,
        robot_depth_camera: DepthCamera,
    ) -> dict[str, Any]:
        """Extract strictly same-timestamp RGB, reference and observed Depth, mask, LiDAR, and GT BEV."""
        truth = self.engine.get_ground_truth()
        collision = self.engine._loaded.collision
        obs = self.last_observation

        # 1. Robot RGB diagnostic preview using the exact same DepthCamera option
        rgb_opt = mujoco.MjvOption()
        rgb_opt.geomgroup[3] = 0
        rgb_opt.geomgroup[4] = 0
        rgb_opt.geomgroup[5] = 1
        rgb_bottom_up, raw_depth_bu = robot_depth_camera.capture(
            self.model, self.data, rgb_opt, context, rgb=True
        )
        robot_rgb = rgb_bottom_up[::-1].copy()

        # 2. Reference and in-range Depth from the official sensor pipeline (or fallback from direct render)
        clean_depth_arr = None
        observed_depth_arr = None
        valid_mask_arr = None
        clean_frames = self.engine.get_clean_depth() if self.enable_sensors else ()
        if clean_frames:
            cf = clean_frames[-1].payload
            clean_depth_arr = np.asarray(cf.values, dtype=np.float32).reshape(cf.shape)
            clean_valid = np.asarray(cf.valid_mask, dtype=bool).reshape(cf.shape)
            clean_depth_arr = np.where(clean_valid, clean_depth_arr, 0.0)
        if obs is not None and self.enable_sensors:
            depth_slot = next(
                (s for s in obs.sensors if s.sensor_id == DEPTH_SENSOR_ID), None
            )
            if depth_slot is not None and depth_slot.sample is not None:
                mp = depth_slot.sample.payload
                observed_depth_arr = np.asarray(mp.values, dtype=np.float32).reshape(mp.shape)
                valid_mask_arr = np.asarray(mp.valid_mask, dtype=bool).reshape(mp.shape)
                observed_depth_arr = np.where(valid_mask_arr, observed_depth_arr, 0.0)

        if clean_depth_arr is None:
            clean_depth_arr = raw_depth_bu[::-1].copy()
        if observed_depth_arr is None:
            observed_depth_arr = clean_depth_arr
        if valid_mask_arr is None:
            valid_mask_arr = (observed_depth_arr >= 0.30) & (observed_depth_arr <= 6.0)

        clean_depth_rgb = colorize_depth(clean_depth_arr, 0.30, 6.0)
        observed_depth_rgb = colorize_depth(observed_depth_arr, 0.30, 6.0)
        valid_mask_rgb = (
            np.repeat(valid_mask_arr[:, :, None], 3, axis=-1).astype(np.uint8) * 255
        )

        # 3. Reference and observed LiDAR 360 from official pipeline
        clean_lidar_arr = clean_lidar_valid = None
        observed_lidar_arr = observed_lidar_valid = None
        clean_scans = self.engine.get_clean_lidar() if self.enable_sensors else ()
        if clean_scans:
            cp = clean_scans[-1].payload
            clean_lidar_arr = np.asarray(cp.values, dtype=np.float32)
            clean_lidar_valid = np.asarray(cp.valid_mask, dtype=bool)
        if obs is not None and self.enable_sensors:
            lidar_slot = next(
                (s for s in obs.sensors if s.sensor_id == LIDAR_SENSOR_ID), None
            )
            if lidar_slot is not None and lidar_slot.sample is not None:
                lp = lidar_slot.sample.payload
                observed_lidar_arr = np.asarray(lp.values, dtype=np.float32)
                observed_lidar_valid = np.asarray(lp.valid_mask, dtype=bool)
        lidar_rgb = render_lidar_panel_rgb(
            clean_lidar_arr, clean_lidar_valid, observed_lidar_arr, observed_lidar_valid
        )

        # 4. GT BEV 80x80 at the exact same tick (pose-dependent in articulated mode!)
        human_prims = (
            self.adapter.export_human_collider_primitives()
            if self.collider_mode == "articulated"
            else None
        )
        gt_tick = extract_gt_tick(
            truth,
            collision,
            gt_config=self.gt_config,
            robot_radius_m=float(self.config.robots.radius_m),
            human_radius_m=float(self.config.scenarios.human_profile.radius_m),
            step_result=self.last_step_result,
            clean_depth_frames=clean_frames,
            clean_lidar_scans=clean_scans,
            human_collider_primitives=human_prims,
        )
        bev_grid = gt_tick["bev"]["gt_bev_occupancy"]
        qa_layers = gt_tick["bev"]["qa_bev_layers"]
        bev_rgb = render_bev_panel_rgb(bev_grid, qa_layers)

        scan_site_id = self.model.site(f"{truth.robot.entity_id}/base_scan_origin").id
        lidar_origin = tuple(float(v) for v in self.data.site_xpos[scan_site_id])
        return {
            "timestamp_ns": truth.stamp.timestamp.time_ns,
            "robot_rgb": robot_rgb,
            "clean_depth_m": clean_depth_arr,
            "observed_depth_m": observed_depth_arr,
            "valid_mask": valid_mask_arr,
            "clean_depth_rgb": clean_depth_rgb,
            "observed_depth_rgb": observed_depth_rgb,
            "valid_mask_rgb": valid_mask_rgb,
            "clean_lidar_m": clean_lidar_arr,
            "clean_lidar_valid": clean_lidar_valid,
            "observed_lidar_m": observed_lidar_arr,
            "observed_lidar_valid": observed_lidar_valid,
            "lidar_rgb": lidar_rgb,
            "lidar_origin_world": lidar_origin,
            "gt_bev": bev_grid,
            "qa_bev_layers": qa_layers,
            "bev_rgb": bev_rgb,
            "gt_tick": gt_tick,
        }

    def close(self) -> None:
        self.engine.close()


def configure_diagnostic_camera(
    model: mujoco.MjModel,
    cam: mujoco.MjvCamera,
    preset: str,
    target_xy: tuple[float, float],
    target_yaw_rad: float = 0.0,
    *,
    distance_scale: float = 1.0,
    corridor_width_m: float | None = None,
) -> None:
    """Position free camera for perspective, side, or top-down views without wall occlusion."""
    mujoco.mjv_defaultFreeCamera(model, cam)
    tx, ty = target_xy
    yaw_deg = degrees(target_yaw_rad)
    narrow = corridor_width_m is not None and corridor_width_m <= 2.5
    if preset == "perspective":
        if narrow:
            # Stay strictly inside narrow corridor walls (|cam_y - ty| < 0.30 m) looking along corridor.
            cam.lookat[:] = (tx, ty, 0.72)
            cam.azimuth = 172.0
            cam.elevation = -18.0
            cam.distance = 2.05 * distance_scale
        else:
            cam.lookat[:] = (tx, ty, 0.82)
            cam.azimuth = yaw_deg + 135.0
            cam.elevation = -20.0
            cam.distance = 2.4 * distance_scale
    elif preset == "side":
        if narrow:
            cam.lookat[:] = (tx, ty, 0.78)
            cam.azimuth = 180.0
            cam.elevation = -10.0
            cam.distance = 2.1 * distance_scale
        else:
            cam.lookat[:] = (tx, ty, 0.85)
            cam.azimuth = yaw_deg + 90.0
            cam.elevation = -6.0
            cam.distance = 2.2 * distance_scale
    elif preset == "top_down":
        # Keep top-down azimuth fixed in world frame (+X right, +Y up) so human yaw rotation
        # is immediately visible against the corridor axis rather than rotating the camera with the actor.
        cam.lookat[:] = (tx, ty, 0.30)
        cam.azimuth = 90.0
        cam.elevation = -89.0
        cam.distance = 3.2 * distance_scale
    else:
        raise ValueError(f"unknown camera preset {preset!r}")


def render_offscreen_frame(
    session: HumanGeometrySession,
    *,
    view_mode: str = "overlay",
    camera_preset: str = "perspective",
    show_physical_footprint: bool = True,
    show_visual_footprint: bool = True,
    show_lidar_rays: bool = True,
    include_view5: bool = False,
    width: int = 960,
    height: int = 640,
    focus_midpoint: bool = False,
    distance_scale: float = 1.0,
) -> tuple[np.ndarray, list[DiagnosticMeasurement], dict[str, Any] | None]:
    """Render one synchronized offscreen frame using headless MuJoCo EGL/OSMesa."""
    model, data = session.model, session.data
    model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), width)
    model.vis.global_.offheight = max(int(model.vis.global_.offheight), height)
    model.vis.headlight.active = 1
    model.vis.headlight.ambient[:] = (0.65, 0.65, 0.65)
    model.vis.headlight.diffuse[:] = (0.55, 0.55, 0.55)

    gl = mujoco.GLContext(width, height)
    gl.make_current()
    context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)
    try:
        scene = mujoco.MjvScene(model, maxgeom=max(12_000, 2 * model.ngeom + 512))
        opt = mujoco.MjvOption()
        configure_view_option(opt, view_mode, collider_mode=session.collider_mode)
        cam = mujoco.MjvCamera()
        truth = session.engine.get_ground_truth()
        measurements, overlays = session.current_measurements_and_overlays()

        if focus_midpoint and truth.humans:
            rx, ry = truth.robot.pose.x, truth.robot.pose.y
            hx, hy = overlays[0]["pose"][0], overlays[0]["pose"][1]
            target_xy = ((rx + hx) / 2.0, (ry + hy) / 2.0)
            target_yaw = 0.0
        elif overlays:
            target_xy = (overlays[0]["pose"][0], overlays[0]["pose"][1])
            target_yaw = overlays[0]["pose"][2]
        else:
            target_xy = (truth.robot.pose.x, truth.robot.pose.y)
            target_yaw = truth.robot.pose.yaw

        configure_diagnostic_camera(
            model,
            cam,
            camera_preset,
            target_xy,
            target_yaw,
            distance_scale=distance_scale,
            corridor_width_m=session.spec.corridor_width_m,
        )

        depth_cam = DepthCamera(model, f"{truth.robot.entity_id}/depth_camera")
        bundle = session.synchronized_sensor_and_bev_bundle(context, depth_cam)

        mujoco.mjv_updateScene(
            model, data, opt, None, cam, mujoco.mjtCatBit.mjCAT_ALL, scene
        )
        inject_diagnostic_overlays(
            scene,
            view_mode=view_mode,
            robot_pose=(truth.robot.pose.x, truth.robot.pose.y, truth.robot.pose.yaw),
            robot_radius_m=float(session.config.robots.radius_m),
            actors_overlay=overlays,
            collider_mode=session.collider_mode,
            show_physical_footprint=show_physical_footprint,
            show_visual_footprint=show_visual_footprint,
            show_lidar_rays=show_lidar_rays,
            lidar_origin_world=bundle["lidar_origin_world"],
            lidar_yaw_rad=truth.robot.pose.yaw,
            lidar_ranges=bundle["observed_lidar_m"],
            lidar_valid=bundle["observed_lidar_valid"],
            has_contact=any(m.robot_human_contact for m in measurements),
        )

        rect = mujoco.MjrRect(0, 0, width, height)
        mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_OFFSCREEN, context)
        mujoco.mjr_render(rect, scene, context)
        rgb_bu = np.empty((height, width, 3), dtype=np.uint8)
        mujoco.mjr_readPixels(rgb_bu, None, rect, context)
        main_rgb = rgb_bu[::-1].copy()

        if include_view5:
            out_rgb = compose_view5_panel(
                main_rgb,
                robot_rgb=bundle["robot_rgb"],
                clean_depth_rgb=bundle["clean_depth_rgb"],
                observed_depth_rgb=bundle["observed_depth_rgb"],
                valid_mask_rgb=bundle["valid_mask_rgb"],
                lidar_rgb=bundle["lidar_rgb"],
                bev_rgb=bundle["bev_rgb"],
            )
        else:
            out_rgb = main_rgb
        return out_rgb, measurements, bundle
    finally:
        context.free()
        gl.free()


def write_measurements_csv(
    path: Path, records: list[DiagnosticMeasurement]
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not records:
        return
    rows = [r.to_flat_dict() for r in records]
    fieldnames = list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
