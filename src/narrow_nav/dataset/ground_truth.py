"""TASK 09.03 ground-truth and label primitives for P2.1, M1-M3, and QA.

All outputs produced by this module belong strictly to the privileged
ground-truth / supervision / QA channel. They must never be exported as
robot policy or World Model inference inputs.
"""

from __future__ import annotations

from copy import deepcopy
from hashlib import sha256
from math import atan2, cos, hypot, sin
from pathlib import Path
from typing import Any

import numpy as np
from omegaconf import OmegaConf

from narrow_nav.core.geometry import body_velocity_to_world, wrap_yaw
from narrow_nav.core.observations import Observation
from narrow_nav.core.protocols import Clearance, ContactEvent, SimulationStepResult
from narrow_nav.core.states import (
    CleanDepthFrame,
    CleanImuSample,
    CleanLidarScan,
    CleanOdometryReference,
    CleanWheelEncoderSample,
    GroundTruthState,
)
from narrow_nav.core.types import Pose2D
from narrow_nav.simulation.world_geometry import (
    Circle,
    Rectangle,
    RotatedRectangle,
    WorldCollision,
    is_static_obstacle_collider,
    is_static_obstacle_id,
)

BEV_CLASS_FREE = 0
BEV_CLASS_WALL = 1
BEV_CLASS_STATIC_OBSTACLE = 2
BEV_CLASS_HUMAN = 3
BEV_CLASS_NAMES = ("free", "wall", "static_obstacle", "human")

FORBIDDEN_POLICY_INPUT_KEYS = frozenset(
    {
        "gt_robot_pose_world",
        "gt_robot_vel_body_inst",
        "gt_robot_vel_world_inst",
        "gt_human_state",
        "gt_human_trajectories",
        "gt_bev_occupancy",
        "qa_bev_layers",
        "action_feasibility_mask_gt",
        "gt_interaction_events",
        "reaction_class_gt",
        "behavior_profile",
        "human_model_policy",
        "human_desired_motion",
        "desired_velocity_world",
        "sensor_clean_reference",
        "clean_depth",
        "clean_lidar",
        "clean_imu",
        "clean_wheel_encoder",
        "clean_odometry",
        "ground_truth",
        "human_valid_mask",
        "human_visibility_mask",
        "executed_velocity_world",
    }
)


def load_gt_primitives_config(path: Path) -> dict[str, Any]:
    """Load and validate the versioned GT primitives YAML configuration."""
    raw = path.read_bytes()
    data = OmegaConf.to_container(
        OmegaConf.load(path), resolve=True, throw_on_missing=True
    )
    if not isinstance(data, dict) or data.get("schema_version") != 1:
        raise ValueError("gt_primitives config requires schema_version=1")
    bev = data["bev"]
    if (bev["grid_height"], bev["grid_width"]) != (120, 120):
        raise ValueError("BEV grid must preserve approved D10 120x120 dimensions")
    if abs(float(bev["resolution_m"]) - 0.05) > 1e-9:
        raise ValueError("BEV resolution_m must preserve approved D10 0.05 m/cell")
    if abs(bev["grid_width"] * bev["resolution_m"] - bev["extent_m"]) > 1e-9:
        raise ValueError("BEV extent_m must equal grid_width * resolution_m")
    if bev.get("encoding") != "multiclass_uint8":
        raise ValueError("BEV encoding must be multiclass_uint8 per approved D10")
    if tuple(bev.get("class_names", ())) != BEV_CLASS_NAMES:
        raise ValueError(f"BEV class_names must match {BEV_CLASS_NAMES}")
    data["config_sha256"] = sha256(raw).hexdigest()
    return data


def _wall_contains_points(
    wall: Rectangle | RotatedRectangle | Circle,
    wx: np.ndarray,
    wy: np.ndarray,
) -> np.ndarray:
    """Vectorized exact inside test for static world colliders."""
    if isinstance(wall, Rectangle):
        return (
            (wx >= wall.x_min)
            & (wx <= wall.x_max)
            & (wy >= wall.y_min)
            & (wy <= wall.y_max)
        )
    if isinstance(wall, Circle):
        return (wx - wall.x) ** 2 + (wy - wall.y) ** 2 <= wall.radius_m**2
    if isinstance(wall, RotatedRectangle):
        dx = wx - wall.x
        dy = wy - wall.y
        c, s = cos(wall.yaw), sin(wall.yaw)
        lx = c * dx + s * dy
        ly = -s * dx + c * dy
        r = wall.local
        return (lx >= r.x_min) & (lx <= r.x_max) & (ly >= r.y_min) & (ly <= r.y_max)
    raise TypeError(f"unsupported wall geometry {type(wall)!r}")


def _floor_contains_points(
    floors: tuple[Rectangle, ...], wx: np.ndarray, wy: np.ndarray
) -> np.ndarray:
    inside = np.zeros(wx.shape, dtype=bool)
    for floor in floors:
        inside |= (
            (wx >= floor.x_min)
            & (wx <= floor.x_max)
            & (wy >= floor.y_min)
            & (wy <= floor.y_max)
        )
    return inside


def _convex_hull_ccw(points_xy: np.ndarray) -> np.ndarray:
    pts = np.unique(np.round(points_xy, 7), axis=0)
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


def _primitive_contains_points_xy(
    prim: dict[str, Any], wx: np.ndarray, wy: np.ndarray
) -> np.ndarray:
    """Vectorized exact XY footprint projection of a 3D MuJoCo capsule, box, or sphere."""
    kind = prim["type"]
    pos = np.asarray(prim["pos"], dtype=np.float64)
    mat = np.asarray(prim["mat"], dtype=np.float64).reshape(3, 3)
    size = np.asarray(prim["size"], dtype=np.float64)
    if kind == "sphere":
        return (wx - pos[0]) ** 2 + (wy - pos[1]) ** 2 <= float(size[0]) ** 2
    if kind == "capsule":
        # MuJoCo capsule local axis is +Z with half-length size[1] and radius size[0].
        axis = mat[:, 2] * float(size[1])
        p0 = pos[:2] - axis[:2]
        p1 = pos[:2] + axis[:2]
        ab = p1 - p0
        ab2 = float(ab[0] * ab[0] + ab[1] * ab[1])
        if ab2 <= 1e-12:
            return (wx - pos[0]) ** 2 + (wy - pos[1]) ** 2 <= float(size[0]) ** 2
        t = np.clip(((wx - p0[0]) * ab[0] + (wy - p0[1]) * ab[1]) / ab2, 0.0, 1.0)
        cx = p0[0] + t * ab[0]
        cy = p0[1] + t * ab[1]
        return (wx - cx) ** 2 + (wy - cy) ** 2 <= float(size[0]) ** 2
    if kind == "box":
        signs = np.array(
            [
                [-1, -1, -1],
                [-1, -1, 1],
                [-1, 1, -1],
                [-1, 1, 1],
                [1, -1, -1],
                [1, -1, 1],
                [1, 1, -1],
                [1, 1, 1],
            ],
            dtype=np.float64,
        )
        corners = pos + (signs * size) @ mat.T
        hull = _convex_hull_ccw(corners[:, :2])
        if len(hull) < 3:
            return np.zeros(wx.shape, dtype=bool)
        inside = np.ones(wx.shape, dtype=bool)
        n = len(hull)
        for i in range(n):
            x0, y0 = hull[i]
            x1, y1 = hull[(i + 1) % n]
            inside &= (x1 - x0) * (wy - y0) - (y1 - y0) * (wx - x0) >= -1e-9
        return inside
    if kind == "cylinder":
        return (wx - pos[0]) ** 2 + (wy - pos[1]) ** 2 <= float(size[0]) ** 2
    raise ValueError(f"unsupported human collider primitive {kind!r}")


def rasterize_gt_bev(
    collision: WorldCollision,
    truth: GroundTruthState,
    *,
    human_radius_m: float,
    bev_config: dict[str, Any],
    anchor_pose: Pose2D | None = None,
    human_collider_primitives: tuple[dict[str, Any], ...] | None = None,
) -> dict[str, Any]:
    """Rasterize 120x120 multi-class GT BEV occupancy (6x6 m @ 0.05 m/cell) in anchor robot_base.

    Semantic classes (uint8):
      0 = free, 1 = wall (architectural walls + out-of-floor), 2 = static_obstacle, 3 = human.
    Priority on overlap: human (3) > static_obstacle (2) > wall (1) > free (0).
    Axis 0 (ix): local +X forward in [-extent/2, +extent/2].
    Axis 1 (iy): local +Y left in [-extent/2, +extent/2].
    """
    h = int(bev_config["grid_height"])
    w = int(bev_config["grid_width"])
    res = float(bev_config["resolution_m"])
    ox, oy = float(bev_config["origin_local_m"][0]), float(bev_config["origin_local_m"][1])
    anchor = truth.robot.pose if anchor_pose is None else anchor_pose

    lx = ox + (np.arange(h, dtype=np.float64) + 0.5) * res
    ly = oy + (np.arange(w, dtype=np.float64) + 0.5) * res
    gx_local, gy_local = np.meshgrid(lx, ly, indexing="ij")

    c, s = cos(anchor.yaw), sin(anchor.yaw)
    wx = anchor.x + c * gx_local - s * gy_local
    wy = anchor.y + s * gx_local + c * gy_local

    static_walls = np.zeros((h, w), dtype=bool)
    static_obstacles = np.zeros((h, w), dtype=bool)
    wall_ids = collision.wall_ids
    for idx, wall in enumerate(collision.walls):
        wid = wall_ids[idx] if idx < len(wall_ids) else None
        hit = _wall_contains_points(wall, wx, wy)
        if is_static_obstacle_collider(wid, wall):
            static_obstacles |= hit
        else:
            static_walls |= hit
    in_floor = _floor_contains_points(collision.floors, wx, wy)
    # Regions outside floor bounds are non-navigable architectural exterior space (wall class).
    out_of_floor = ~in_floor
    wall_total = static_walls | out_of_floor
    static_occupied = wall_total | static_obstacles

    dynamic_humans = np.zeros((h, w), dtype=bool)
    if human_collider_primitives:
        for prim in human_collider_primitives:
            dynamic_humans |= _primitive_contains_points_xy(prim, wx, wy)
        human_geometry_mode = "pose_dependent_articulated_primitives"
    else:
        r2 = float(human_radius_m) ** 2
        for human in truth.humans:
            dynamic_humans |= (wx - human.pose.x) ** 2 + (wy - human.pose.y) ** 2 <= r2
        human_geometry_mode = "fixed_cylinder_disc"

    # Multi-class uint8 grid: 0=free, 1=wall, 2=static_obstacle, 3=human
    multiclass = np.full((h, w), BEV_CLASS_FREE, dtype=np.uint8)
    multiclass[wall_total] = BEV_CLASS_WALL
    multiclass[static_obstacles] = BEV_CLASS_STATIC_OBSTACLE
    multiclass[dynamic_humans] = BEV_CLASS_HUMAN

    class_channels = np.stack(
        [
            (multiclass == BEV_CLASS_FREE).astype(np.uint8),
            (multiclass == BEV_CLASS_WALL).astype(np.uint8),
            (multiclass == BEV_CLASS_STATIC_OBSTACLE).astype(np.uint8),
            (multiclass == BEV_CLASS_HUMAN).astype(np.uint8),
        ],
        axis=0,
    )
    binary = (multiclass != BEV_CLASS_FREE).astype(np.uint8)
    return {
        "gt_bev_occupancy": multiclass,
        "gt_bev_class_channels": class_channels,
        "qa_bev_layers": {
            "static_wall_occupancy": static_walls,
            "static_obstacle_occupancy": static_obstacles,
            "out_of_floor_mask": out_of_floor,
            "static_total_occupancy": static_occupied,
            "dynamic_human_occupancy": dynamic_humans,
            "binary_occupancy": binary,
        },
        "metadata": {
            "shape": [h, w],
            "class_channels_shape": [len(BEV_CLASS_NAMES), h, w],
            "class_names": list(BEV_CLASS_NAMES),
            "class_ids": {
                "free": BEV_CLASS_FREE,
                "wall": BEV_CLASS_WALL,
                "static_obstacle": BEV_CLASS_STATIC_OBSTACLE,
                "human": BEV_CLASS_HUMAN,
            },
            "resolution_m": res,
            "extent_m": float(bev_config["extent_m"]),
            "origin_local_m": [ox, oy],
            "axes": list(bev_config["axes"]),
            "frame_id": "anchor_robot_base",
            "anchor_pose_world_m_rad": [anchor.x, anchor.y, anchor.yaw],
            "raster_rule": bev_config["raster_rule"],
            "human_geometry_mode": human_geometry_mode,
            "encoding": bev_config["encoding"],
            "channel": "ground_truth_only",
        },
    }


def _segment_clear_of_walls(
    collision: WorldCollision,
    p0: tuple[float, float],
    p1: tuple[float, float],
    *,
    samples: int = 64,
) -> bool:
    """Test whether line-of-sight segment p0->p1 intersects any static wall collider."""
    ts = np.linspace(0.0, 1.0, samples)
    xs = p0[0] + ts * (p1[0] - p0[0])
    ys = p0[1] + ts * (p1[1] - p0[1])
    for wall in collision.walls:
        if np.any(_wall_contains_points(wall, xs, ys)):
            return False
    return True


def compute_geometric_visibility_mask(
    collision: WorldCollision,
    truth: GroundTruthState,
    *,
    n_max: int,
    max_range_m: float,
    hfov_rad: float,
    sensor_origin_robot_xy: tuple[float, float] = (0.0, 0.0),
) -> dict[str, Any]:
    """Compute provisional geometric FOV + range + wall-LOS visibility per actor slot.

    Explicitly distinct from `human_valid_mask` (existence/GT validity). Full
    multi-sensor visibility calibration belongs to TASK 09.06.
    """
    n_actors = len(truth.humans)
    if n_actors > n_max:
        raise ValueError(f"scene has {n_actors} humans exceeding n_max={n_max}")
    robot = truth.robot.pose
    c, s = cos(robot.yaw), sin(robot.yaw)
    ox = robot.x + c * sensor_origin_robot_xy[0] - s * sensor_origin_robot_xy[1]
    oy = robot.y + s * sensor_origin_robot_xy[0] + c * sensor_origin_robot_xy[1]

    vis = np.zeros(n_max, dtype=bool)
    reasons: list[str | None] = [None] * n_max
    half_fov = hfov_rad / 2.0

    for idx, human in enumerate(truth.humans):
        dx = human.pose.x - ox
        dy = human.pose.y - oy
        rng = hypot(dx, dy)
        bearing = wrap_yaw(atan2(dy, dx) - robot.yaw)
        if rng > max_range_m:
            reasons[idx] = "out_of_range"
        elif abs(bearing) > half_fov:
            reasons[idx] = "outside_fov"
        elif not _segment_clear_of_walls(
            collision, (ox, oy), (human.pose.x, human.pose.y)
        ):
            reasons[idx] = "occluded_by_wall"
        else:
            vis[idx] = True
            reasons[idx] = "visible"
    for pad_idx in range(n_actors, n_max):
        reasons[pad_idx] = "padding_slot"

    return {
        "human_visibility_mask": vis,
        "visibility_status": "geometric_fov_raycast_provisional",
        "visibility_reasons": tuple(reasons),
        "max_range_m": float(max_range_m),
        "hfov_rad": float(hfov_rad),
        "pending_dependency": "full_sensor_visibility_calibration_in_task_09_06",
    }


def compute_action_feasibility_mask_gt(
    collision: WorldCollision,
    truth: GroundTruthState,
    candidate_twists_body: np.ndarray | list[list[list[float]]] | list[list[float]],
    *,
    robot_radius_m: float,
    human_radius_m: float,
    horizon_dt_s: float = 0.1,
    planning_margin_m: float = 0.05,
    integration_substeps: int = 4,
    future_human_xy_world: np.ndarray | None = None,
) -> dict[str, Any]:
    """Evaluate GT geometric feasibility for B candidate robot action sequences.

    Parameters
    ----------
    candidate_twists_body:
        Either shape `(B, 3)` (single-step constant twist) or `(B, H, 3)`
        sequences of `(vx, vy, omega)` in `robot_base`.
    future_human_xy_world:
        Optional `(H, N, 2)` GT human positions over horizon steps for offline
        evaluation; when omitted, checks against current GT snapshot (`static_snapshot_gt`).
    """
    arr = np.asarray(candidate_twists_body, dtype=np.float64)
    if arr.ndim == 2 and arr.shape[1] == 3:
        arr = arr[:, None, :]
    if arr.ndim != 3 or arr.shape[2] != 3:
        raise ValueError("candidate_twists_body must have shape (B, 3) or (B, H, 3)")
    if not np.all(np.isfinite(arr)):
        raise ValueError("candidate twists must be finite")

    batch, horizon, _ = arr.shape
    sub_dt = float(horizon_dt_s) / int(integration_substeps)
    wall_req = float(robot_radius_m) + float(planning_margin_m)
    human_req = float(robot_radius_m) + float(human_radius_m) + float(planning_margin_m)

    if future_human_xy_world is not None:
        hum_seq = np.asarray(future_human_xy_world, dtype=np.float64)
        if hum_seq.shape[0] != horizon or hum_seq.ndim != 3 or hum_seq.shape[2] != 2:
            raise ValueError("future_human_xy_world must have shape (H, N, 2)")
        mode = "trajectory_gt"
    else:
        hum_xy_now = np.array(
            [(h.pose.x, h.pose.y) for h in truth.humans], dtype=np.float64
        ).reshape(-1, 2)
        hum_seq = np.repeat(hum_xy_now[None, :, :], horizon, axis=0)
        mode = "static_snapshot_gt"

    mask = np.ones(batch, dtype=bool)
    min_wall_clear = np.full(batch, np.inf, dtype=np.float64)
    min_human_clear = np.full(batch, np.inf, dtype=np.float64)
    reasons: list[str | None] = [None] * batch

    for b in range(batch):
        x = truth.robot.pose.x
        y = truth.robot.pose.y
        yaw = truth.robot.pose.yaw
        wall_hit = False
        human_hit = False
        for h_idx in range(horizon):
            vx, vy, wz = arr[b, h_idx]
            humans_step = hum_seq[h_idx]
            for _ in range(integration_substeps):
                c, s = cos(yaw), sin(yaw)
                x += (c * vx - s * vy) * sub_dt
                y += (s * vx + c * vy) * sub_dt
                yaw = wrap_yaw(yaw + wz * sub_dt)

                if not any(fl.contains(x, y) for fl in collision.floors):
                    w_clear = -1.0
                else:
                    w_clear = min(w.signed_distance(x, y) for w in collision.walls) - robot_radius_m
                min_wall_clear[b] = min(min_wall_clear[b], w_clear)
                if w_clear < planning_margin_m or not collision.contains(x, y, wall_req):
                    wall_hit = True

                if len(humans_step):
                    d_centers = np.hypot(humans_step[:, 0] - x, humans_step[:, 1] - y)
                    h_clear = float(d_centers.min()) - robot_radius_m - human_radius_m
                    min_human_clear[b] = min(min_human_clear[b], h_clear)
                    if float(d_centers.min()) < human_req:
                        human_hit = True

        if wall_hit and human_hit:
            mask[b] = False
            reasons[b] = "wall_and_human_collision"
        elif wall_hit:
            mask[b] = False
            reasons[b] = "wall_collision"
        elif human_hit:
            mask[b] = False
            reasons[b] = "human_collision"

    return {
        "action_feasibility_mask_gt": mask,
        "candidate_min_wall_clearance_m": min_wall_clear,
        "candidate_min_human_clearance_m": (
            min_human_clear if len(truth.humans) else None
        ),
        "infeasible_reasons": tuple(reasons),
        "mode": mode,
        "planning_margin_m": float(planning_margin_m),
        "horizon_steps": horizon,
        "horizon_dt_s": float(horizon_dt_s),
        "channel": "ground_truth_only",
        "inference_input": False,
    }


def extract_gt_tick(
    truth: GroundTruthState,
    collision: WorldCollision,
    *,
    gt_config: dict[str, Any],
    robot_radius_m: float,
    human_radius_m: float,
    step_result: SimulationStepResult | None = None,
    clearance: Clearance | None = None,
    actor_provenance: dict[str, dict[str, Any]] | None = None,
    backend_id: str | None = None,
    desired_velocity_by_id: dict[str, tuple[float, float]] | None = None,
    clean_depth_frames: tuple[CleanDepthFrame, ...] = (),
    clean_lidar_scans: tuple[CleanLidarScan, ...] = (),
    clean_imu_samples: tuple[CleanImuSample, ...] = (),
    clean_wheel_encoder_samples: tuple[CleanWheelEncoderSample, ...] = (),
    clean_odometry_refs: tuple[CleanOdometryReference, ...] = (),
    n_max: int | None = None,
    anchor_pose: Pose2D | None = None,
    visibility_fov_config: dict[str, float] | None = None,
    sensor_calibration: Any | None = None,
    candidate_twists_body: Any | None = None,
    human_collider_primitives: tuple[dict[str, Any], ...] | None = None,
    deadlock_state: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Build a complete P2.1 GT primitive record for a reset or step tick."""
    roster_n_max = int(
        gt_config["roster"]["default_n_max"] if n_max is None else n_max
    )
    humans = truth.humans
    n_humans = len(humans)
    if n_humans > roster_n_max:
        raise ValueError(f"human count {n_humans} exceeds roster n_max={roster_n_max}")

    # 1. Robot instantaneous pose & velocity (both robot_base and world frames)
    r_pose = truth.robot.pose
    r_vel_body = truth.robot.velocity
    r_vel_world = body_velocity_to_world(r_vel_body, r_pose)

    if step_result is not None:
        exe_r = step_result.executed.robot.velocity
        robot_executed_body = [exe_r.linear_x, exe_r.linear_y, exe_r.angular_z]
        robot_executed_status = "available"
    else:
        robot_executed_body = None
        robot_executed_status = "not_applicable_at_reset"

    # 2. Stable padded human roster arrays [Nmax, ...]
    actor_ids: list[str | None] = [None] * roster_n_max
    group_ids: list[str | None] = [None] * roster_n_max
    valid_mask = np.zeros(roster_n_max, dtype=bool)
    human_state = np.zeros((roster_n_max, 4), dtype=np.float64)
    human_yaw = np.zeros(roster_n_max, dtype=np.float64)
    human_goal = np.zeros((roster_n_max, 2), dtype=np.float64)

    desired_vel = np.zeros((roster_n_max, 2), dtype=np.float64)
    desired_valid = np.zeros(roster_n_max, dtype=bool)
    requested_vel = np.zeros((roster_n_max, 2), dtype=np.float64)
    limited_vel = np.zeros((roster_n_max, 2), dtype=np.float64)
    executed_vel = np.zeros((roster_n_max, 2), dtype=np.float64)
    motion_stages_available = step_result is not None

    req_map = (
        {m.entity_id: m.velocity for m in step_result.requested.humans}
        if step_result is not None
        else {}
    )
    lim_map = (
        {m.entity_id: m.velocity for m in step_result.limited.humans}
        if step_result is not None
        else {}
    )
    exe_map = (
        {m.entity_id: m.velocity for m in step_result.executed.humans}
        if step_result is not None
        else {}
    )

    reaction_classes: list[str | None] = [None] * roster_n_max
    behavior_profiles: list[str | None] = [None] * roster_n_max

    for idx, human in enumerate(humans):
        aid = human.entity_id
        actor_ids[idx] = aid
        valid_mask[idx] = True
        human_state[idx] = (
            human.pose.x,
            human.pose.y,
            human.velocity.linear_x,
            human.velocity.linear_y,
        )
        human_yaw[idx] = human.pose.yaw
        human_goal[idx] = (human.goal.x, human.goal.y)

        if actor_provenance and aid in actor_provenance:
            prov = actor_provenance[aid]
            group_ids[idx] = prov.get("group_id")
            reaction_classes[idx] = prov.get("reaction_class_gt")
            behavior_profiles[idx] = prov.get("behavior_profile")

        if (
            backend_id == "orca"
            and desired_velocity_by_id is not None
            and aid in desired_velocity_by_id
        ):
            desired_vel[idx] = desired_velocity_by_id[aid]
            desired_valid[idx] = True

        if step_result is not None:
            rv = req_map[aid]
            lv = lim_map[aid]
            ev = exe_map[aid]
            requested_vel[idx] = (rv.linear_x, rv.linear_y)
            limited_vel[idx] = (lv.linear_x, lv.linear_y)
            executed_vel[idx] = (ev.linear_x, ev.linear_y)

    # 3. Substep contacts, clearance, and interaction events (separating WC walls vs SC static obstacles)
    contacts: tuple[ContactEvent, ...] = (
        step_result.contacts if step_result is not None else ()
    )
    end_time_ns = truth.stamp.timestamp.time_ns
    robot_id = truth.robot.entity_id

    def _static_other_id(c: ContactEvent) -> str:
        return c.second_id if c.first_id == robot_id else c.first_id

    is_collision_static_obstacle = any(
        c.kind == "robot_wall" and is_static_obstacle_id(_static_other_id(c))
        for c in contacts
    )
    is_collision_wall = any(
        c.kind == "robot_wall" and not is_static_obstacle_id(_static_other_id(c))
        for c in contacts
    )
    is_collision_human = any(c.kind == "robot_human" for c in contacts)
    has_transient_substep_contact = any(c.time_ns < end_time_ns for c in contacts)

    eff_clearance = (
        clearance
        if clearance is not None
        else (step_result.clearance if step_result is not None else None)
    )
    center_distances = [
        hypot(h.pose.x - r_pose.x, h.pose.y - r_pose.y) for h in humans
    ]
    min_center_dist = min(center_distances) if center_distances else None
    min_edge_dist = (
        eff_clearance.robot_human_m
        if eff_clearance is not None
        else (
            None
            if min_center_dist is None
            else min_center_dist - robot_radius_m - human_radius_m
        )
    )

    # 4. BEV raster in anchor frame
    bev = rasterize_gt_bev(
        collision,
        truth,
        human_radius_m=human_radius_m,
        bev_config=gt_config["bev"],
        anchor_pose=anchor_pose,
        human_collider_primitives=human_collider_primitives,
    )

    # 5. Visibility (strictly separated from human_valid_mask)
    if sensor_calibration is not None:
        from .visibility_qa import compute_calibrated_gt_visibility

        visibility = compute_calibrated_gt_visibility(
            collision,
            truth,
            sensor_calibration,
            n_max=roster_n_max,
            human_radius_m=human_radius_m,
            clean_depth=clean_depth_frames[-1] if clean_depth_frames else None,
            clean_lidar=clean_lidar_scans[-1] if clean_lidar_scans else None,
        )
    elif visibility_fov_config is not None:
        visibility = compute_geometric_visibility_mask(
            collision,
            truth,
            n_max=roster_n_max,
            max_range_m=visibility_fov_config["max_range_m"],
            hfov_rad=visibility_fov_config["hfov_rad"],
            sensor_origin_robot_xy=tuple(
                visibility_fov_config.get("sensor_origin_robot_xy", (0.0, 0.0))
            ),
        )
    else:
        visibility = {
            "human_visibility_mask": None,
            "visibility_status": "pending_sensor_calibration_09_06",
            "visibility_reasons": None,
            "pending_dependency": "full_sensor_visibility_calibration_in_task_09_06",
        }

    # 6. GT action feasibility oracle (optional per tick when candidates supplied)
    if candidate_twists_body is not None:
        feasibility = compute_action_feasibility_mask_gt(
            collision,
            truth,
            candidate_twists_body,
            robot_radius_m=robot_radius_m,
            human_radius_m=human_radius_m,
            horizon_dt_s=float(gt_config["feasibility"]["horizon_dt_s"]),
            planning_margin_m=float(gt_config["feasibility"]["planning_margin_m"]),
            integration_substeps=int(gt_config["feasibility"]["integration_substeps"]),
        )
    else:
        feasibility = {
            "action_feasibility_mask_gt": None,
            "status": "no_candidates_provided_at_tick",
            "channel": "ground_truth_only",
            "inference_input": False,
        }

    # 7. Clean sensor reference registry (explicit pending statuses, no fabricated zeros)
    clean_refs = {
        "depth": (
            {
                "status": "available",
                "frame_count": len(clean_depth_frames),
                "sample_indices": [f.sample_index for f in clean_depth_frames],
                "capture_times_ns": [f.capture_time_ns for f in clean_depth_frames],
                "frame_ids": [f.frame_id for f in clean_depth_frames],
            }
            if clean_depth_frames
            else {"status": "not_configured_in_profile", "payload": None}
        ),
        "lidar": (
            {
                "status": "available",
                "scan_count": len(clean_lidar_scans),
                "sample_indices": [s.sample_index for s in clean_lidar_scans],
                "capture_times_ns": [s.capture_time_ns for s in clean_lidar_scans],
                "frame_ids": [s.frame_id for s in clean_lidar_scans],
            }
            if clean_lidar_scans
            else {"status": "not_configured_in_profile", "payload": None}
        ),
        "odometry": (
            {
                "status": "available",
                "sample_count": len(clean_odometry_refs),
                "sample_indices": [r.sample_index for r in clean_odometry_refs],
                "capture_times_ns": [r.capture_time_ns for r in clean_odometry_refs],
                "frame_ids": [r.frame_id for r in clean_odometry_refs],
            }
            if clean_odometry_refs
            else {"status": "not_configured_in_profile", "payload": None}
        ),
        "imu": (
            {
                "status": "available",
                "sample_count": len(clean_imu_samples),
                "sample_indices": [s.sample_index for s in clean_imu_samples],
                "capture_times_ns": [s.capture_time_ns for s in clean_imu_samples],
                "frame_ids": [s.frame_id for s in clean_imu_samples],
                "gravity_convention": "specific_force_plus_z_up",
            }
            if clean_imu_samples
            else {"status": "not_configured_in_profile", "payload": None}
        ),
        "encoder": (
            {
                "status": "available",
                "sample_count": len(clean_wheel_encoder_samples),
                "sample_indices": [s.sample_index for s in clean_wheel_encoder_samples],
                "capture_times_ns": [
                    s.capture_time_ns for s in clean_wheel_encoder_samples
                ],
                "frame_ids": [s.frame_id for s in clean_wheel_encoder_samples],
            }
            if clean_wheel_encoder_samples
            else {"status": "not_configured_in_profile", "payload": None}
        ),
    }

    return {
        "schema_version": 1,
        "profile_id": gt_config["profile_id"],
        "config_sha256": gt_config["config_sha256"],
        "channel": "ground_truth_only",
        "inference_input": False,
        "tick": truth.stamp.timestamp.tick,
        "time_ns": end_time_ns,
        "episode_id": truth.stamp.episode_id,
        "episode_seed": truth.stamp.episode_seed,
        "robot": {
            "entity_id": truth.robot.entity_id,
            "gt_robot_pose_world": [r_pose.x, r_pose.y, r_pose.yaw],
            "gt_robot_pose_frame_id": "world",
            "gt_robot_vel_body_inst": [
                r_vel_body.linear_x,
                r_vel_body.linear_y,
                r_vel_body.angular_z,
            ],
            "gt_robot_vel_body_frame_id": "robot_base",
            "gt_robot_vel_world_inst": [
                r_vel_world.linear_x,
                r_vel_world.linear_y,
                r_vel_body.angular_z,
            ],
            "gt_robot_vel_world_frame_id": "world",
            "robot_executed_twist_body": robot_executed_body,
            "robot_executed_status": robot_executed_status,
            "velocity_semantics_note": (
                "gt_robot_vel_* is instantaneous at end of tick; "
                "robot_executed_twist_body is interval-averaged displacement/dt."
            ),
        },
        "humans": {
            "n_active": n_humans,
            "n_max": roster_n_max,
            "human_actor_ids": tuple(actor_ids),
            "human_group_ids": tuple(group_ids),
            "human_valid_mask": valid_mask,
            "gt_human_state": human_state,
            "gt_human_state_columns": ("x_m", "y_m", "vx_mps", "vy_mps"),
            "gt_human_state_frame_id": "world",
            "human_yaw_world_rad": human_yaw,
            "human_goal_world_m": human_goal,
            "human_model_policy": {
                "motion_engine": backend_id,
                "behavior_profiles": tuple(behavior_profiles),
                "reaction_class_gt": tuple(reaction_classes),
                "channel": "ground_truth_only",
                "inference_feature": False,
                "actor_provenance": deepcopy(actor_provenance) if actor_provenance else None,
            },
            "human_desired_motion": {
                "values_world_mps": desired_vel,
                "valid_mask": desired_valid,
                "status": (
                    "available"
                    if backend_id == "orca" and np.any(desired_valid)
                    else "unavailable"
                ),
                "reason": (
                    None
                    if backend_id == "orca" and np.any(desired_valid)
                    else "engine_does_not_expose_native_desired_velocity"
                ),
            },
            "human_motion_stages": {
                "available": motion_stages_available,
                "requested_velocity_world_mps": (
                    requested_vel if motion_stages_available else None
                ),
                "limited_velocity_world_mps": (
                    limited_vel if motion_stages_available else None
                ),
                "executed_velocity_world_mps": (
                    executed_vel if motion_stages_available else None
                ),
            },
        },
        "visibility": visibility,
        "bev": bev,
        "gt_interaction_events": {
            "is_collision_wall": is_collision_wall,
            "is_collision_static_obstacle": is_collision_static_obstacle,
            "is_collision_human": is_collision_human,
            "has_transient_substep_contact": has_transient_substep_contact,
            "substep_contacts": [
                {
                    "time_ns": c.time_ns,
                    "kind": c.kind,
                    "first_id": c.first_id,
                    "second_id": c.second_id,
                }
                for c in contacts
            ],
            "min_distance_to_human_edge_m": min_edge_dist,
            "min_distance_to_human_center_m": min_center_dist,
            "clearance_m": (
                {
                    "robot_wall_m": eff_clearance.robot_wall_m,
                    "robot_human_m": eff_clearance.robot_human_m,
                    "human_wall_m": eff_clearance.human_wall_m,
                    "human_human_m": eff_clearance.human_human_m,
                }
                if eff_clearance is not None
                else None
            ),
            "human_motion_blocked_substeps": (
                step_result.human_motion_blocked_substeps
                if step_result is not None
                else 0
            ),
            "is_deadlock": (
                bool(deadlock_state["is_deadlock"])
                if deadlock_state is not None
                else None
            ),
            "deadlock_status": (
                str(deadlock_state.get("state", "evaluated_p5_v1"))
                if deadlock_state is not None
                else "deferred_to_task_09_10"
            ),
            "deadlock_type": (
                deadlock_state.get("deadlock_type")
                if deadlock_state is not None
                else None
            ),
        },
        "feasibility": feasibility,
        "sensor_clean_reference": clean_refs,
        "future_tensors": {
            "status": "offline_constructed_in_task_09_12",
            "gt_human_trajectories_future": None,
            "gt_bev_occupancy_future": None,
        },
    }


def export_policy_observation_bundle(observation: Observation) -> dict[str, Any]:
    """Serialize strictly robot-visible Observation for policy/WM input without GT."""
    bundle = {
        "schema_version": observation.stamp.schema_version,
        "episode_id": observation.stamp.episode_id,
        "tick": observation.stamp.timestamp.tick,
        "time_ns": observation.stamp.timestamp.time_ns,
        "sensors": {
            slot.sensor_id: {
                "status": slot.status,
                "reason": slot.reason,
                "sample_index": (
                    slot.sample.sample_index if slot.sample is not None else None
                ),
                "capture_time_ns": (
                    slot.sample.capture_time_ns if slot.sample is not None else None
                ),
                "available_time_ns": (
                    slot.sample.available_time_ns if slot.sample is not None else None
                ),
                "frame_id": slot.sample.frame_id if slot.sample is not None else None,
            }
            for slot in observation.sensors
        },
    }
    assert_policy_input_excludes_gt(bundle)
    return bundle


def assert_policy_input_excludes_gt(payload: Any, *, _path: str = "root") -> None:
    """Recursively assert that no privileged GT/QA key appears in policy inputs."""
    if isinstance(payload, Observation):
        for slot in payload.sensors:
            if slot.sensor_id in FORBIDDEN_POLICY_INPUT_KEYS:
                raise AssertionError(
                    f"Policy Observation leaked GT slot {slot.sensor_id!r}"
                )
        return
    if isinstance(payload, dict):
        for key, value in payload.items():
            if str(key) in FORBIDDEN_POLICY_INPUT_KEYS:
                raise AssertionError(
                    f"Policy input leaked privileged GT key {key!r} at {_path}"
                )
            assert_policy_input_excludes_gt(value, _path=f"{_path}.{key}")
    elif isinstance(payload, (list, tuple)):
        for idx, item in enumerate(payload):
            assert_policy_input_excludes_gt(item, _path=f"{_path}[{idx}]")
