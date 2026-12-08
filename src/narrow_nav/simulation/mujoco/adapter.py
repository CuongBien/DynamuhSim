"""Native MuJoCo model, state extraction and contact sampling."""

from dataclasses import replace
from itertools import combinations
from math import atan2, cos, hypot, sin
from random import Random
from typing import Any

import mujoco
import numpy as np

from narrow_nav.core.actions import MotionBatch
from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.geometry import wrap_yaw
from narrow_nav.core.metadata import EpisodeMetadata, SnapshotMetadata
from narrow_nav.core.protocols import (
    AdapterSnapshot,
    AdapterStepResult,
    Clearance,
    SensorSeed,
)
from narrow_nav.core.states import GroundTruthState, HumanState, RobotState
from narrow_nav.core.types import (
    NS_PER_SECOND,
    ROBOT_BASE_FRAME,
    WORLD_FRAME,
    Pose2D,
    Timestamp,
    Twist2D,
    Velocity2D,
)
from narrow_nav.visualization.human_skin import bone_name

from ..backend import SimulationError
from ..collision_monitor import contact_events
from ..depth_config import DEPTH_FRAME_ID
from ..entity_registry import EntityRegistry
from ..human_motion import heading_from_velocity
from ..lidar_config import LIDAR_FRAME_ID
from ..proprioception_config import (
    IMU_FRAME_ID,
    ODOMETRY_FRAME_ID,
)
from ..robot_controller import DriveProfile
from ..world_builder import BuiltWorld
from ..world_geometry import GEOMETRY_TOLERANCE_M, WorldCollision, is_yield_bay_cap
from .appearance import apply_appearance
from .depth_camera import D435iCapture
from .geometry import collision_geometry
from .human_visuals import HumanVisuals
from .lidar_sensor import Lidar2DCapture
from .proprioception_sensors import (
    ImuCapture,
    OdometryCapture,
    WheelEncoderCapture,
)

_BAD_WARNINGS = (
    mujoco.mjtWarning.mjWARN_BADQPOS,
    mujoco.mjtWarning.mjWARN_BADQVEL,
    mujoco.mjtWarning.mjWARN_BADQACC,
    mujoco.mjtWarning.mjWARN_BADCTRL,
)


class MuJoCoAdapter:
    """All native objects and indices are private to this adapter."""

    not_observable_solver = ("human_wall", "human_human")

    def __init__(
        self, *, human_motion_enabled: bool = False, capture_truth: bool = False,
        appearance_seed: int | None = None
    ) -> None:
        self._capture_truth = capture_truth
        self._appearance_seed = appearance_seed
        self._human_motion_enabled = human_motion_enabled
        self._model: mujoco.MjModel | None = None
        self._data: mujoco.MjData | None = None
        self._metadata: EpisodeMetadata | None = None
        self._rng: Random | None = None
        self._visuals: HumanVisuals | None = None
        self._depth: D435iCapture | None = None
        self._depth_context: mujoco.MjrContext | None = None
        self._lidar: Lidar2DCapture | None = None
        self._imu: ImuCapture | None = None
        self._wheel_encoder: WheelEncoderCapture | None = None
        self._odometry: OdometryCapture | None = None
        self._human_collider_mode: str = "fixed_cylinder"
        self._human_yaw_offsets: dict[str, float] = {}
        self._human_clip_overrides: dict[str, str] = {}
        self._enforce_articulated_guard: bool = True
        self._robot_col_geoms: tuple[int, ...] = ()
        self._wall_col_geoms: tuple[int, ...] = ()
        self._human_col_geoms: dict[str, tuple[int, ...]] = {}
        self._geom_names: tuple[str, ...] = ()
        self._last_contact_details: tuple[dict[str, Any], ...] = ()

    @property
    def version(self) -> str:
        return mujoco.mj_versionString()

    @property
    def human_collider_mode(self) -> str:
        return self._human_collider_mode

    @property
    def last_contact_details(self) -> tuple[dict[str, Any], ...]:
        """Exact MuJoCo solver contacts (with geom/body-part names) from the last step."""
        return self._last_contact_details

    def set_human_pose_controls(
        self,
        *,
        yaw_offsets_rad: dict[str, float] | None = None,
        clip_overrides: dict[str, str] | None = None,
        enforce_articulated_guard: bool | None = None,
    ) -> None:
        """Configure optional body-yaw rotation offsets, animation clip overrides, or guard state."""
        if yaw_offsets_rad is not None:
            self._human_yaw_offsets = {
                str(k): float(v) for k, v in yaw_offsets_rad.items()
            }
        if clip_overrides is not None:
            self._human_clip_overrides = {
                str(k): str(v) for k, v in clip_overrides.items()
            }
        if enforce_articulated_guard is not None:
            self._enforce_articulated_guard = bool(enforce_articulated_guard)

    def refresh_human_pose(self, time_s: float | None = None) -> None:
        """Re-evaluate articulated human bone poses immediately (e.g. after changing yaw offset)."""
        model, data = self._native()
        if self._visuals is None:
            return
        t_s = float(data.time) if time_s is None else float(time_s)
        if self._human_motion_enabled and self._visuals._animator is not None:
            speeds = {
                spawn.entity_id: hypot(float(vx), float(vy))
                for (spawn, _), (vx, vy) in zip(
                    self._humans, self._human_velocities, strict=True
                )
            }
            self._visuals.update(
                model,
                data,
                t_s,
                speeds_mps=speeds,
                dt_s=0.0,
                yaw_offsets_rad=self._human_yaw_offsets or None,
                clip_overrides=self._human_clip_overrides or None,
            )
        else:
            self._visuals.update(
                model,
                data,
                t_s,
                yaw_offsets_rad=self._human_yaw_offsets or None,
                clip_overrides=self._human_clip_overrides or None,
            )
        mujoco.mj_forward(model, data)

    def load(self, world: BuiltWorld, drive: DriveProfile) -> WorldCollision:
        model = mujoco.MjSpec.from_string(
            world.mjcf, assets=dict(world.visual_assets)
        ).compile()
        if self._appearance_seed is not None:
            apply_appearance(model, self._appearance_seed)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        visuals = HumanVisuals(
            model, world.skin_actors, body_twist_mode=world.human_body_twist_mode
        )
        scene = world.scene
        walls = tuple(
            model.geom(index).name
            for index in range(model.ngeom)
            if model.geom_bodyid[index] == 0 and model.geom_group[index] in (1, 3)
        )
        registry = EntityRegistry(
            scene.robot.entity_id,
            tuple(human.entity_id for human in scene.humans),
            walls,
        )
        body_ids = {
            model.body(name).id: name for name in (registry.robot, *registry.humans)
        }
        # Map Quaternius mocap bone bodies to their owning dynamic human entity so
        # solver contacts on articulated colliders report the exact human entity_id.
        human_id_set = set(registry.humans)
        for actor in world.skin_actors:
            if not actor.fixed and actor.actor_id in human_id_set:
                for bone_idx in range(len(actor.character.parents)):
                    b_id = model.body(bone_name(actor.actor_id, bone_idx)).id
                    body_ids[b_id] = actor.actor_id

        geom_entities = []
        geom_names = []
        robot_col_geoms: list[int] = []
        wall_col_geoms: list[int] = []
        human_col_geoms: dict[str, list[int]] = {h: [] for h in registry.humans}
        for index, body_id in enumerate(model.geom_bodyid):
            gname = model.geom(index).name
            geom_names.append(gname)
            entity = None
            if body_id == 0:
                entity = gname if gname in walls else None
            else:
                cur = int(body_id)
                while cur != 0 and cur not in body_ids:
                    cur = int(model.body_parentid[cur])
                entity = body_ids.get(cur)
            geom_entities.append(entity)

            active_col = bool(model.geom_contype[index] or model.geom_conaffinity[index])
            if not active_col:
                continue
            if entity == registry.robot:
                robot_col_geoms.append(index)
            elif entity in human_col_geoms:
                human_col_geoms[entity].append(index)
            elif (
                body_id == 0
                and model.geom_group[index] in (1, 3)
                and not is_yield_bay_cap(gname)
            ):
                wall_col_geoms.append(index)

        actuator_ids = tuple(
            model.actuator(f"{registry.robot}/{name}_drive").id for name in drive.wheels
        )
        collision = collision_geometry(model, data)
        humans = tuple(
            (human, model.body(human.entity_id).id) for human in scene.humans
        )
        human_body_ids = [body_id for _, body_id in humans]
        human_mocap_ids = model.body_mocapid[human_body_ids].tolist()
        if any(mocap_id < 0 for mocap_id in human_mocap_ids):
            raise ConfigurationError("human roots must be mocap bodies")

        if self._depth is not None:
            self._depth.close()
            self._depth = None
        self._lidar = None
        self._imu = None
        self._wheel_encoder = None
        self._odometry = None
        self._model, self._data = model, data
        self._drive, self._registry = drive, registry
        self._robot_body = model.body(registry.robot).id
        self._humans = humans
        self._human_body_ids = human_body_ids
        self._human_mocap_ids = human_mocap_ids
        self._human_radii = tuple(spawn.radius_m for spawn, _ in humans)
        self._collision = collision
        self._geom_entities = tuple(geom_entities)
        self._geom_names = tuple(geom_names)
        self._human_collider_mode = world.human_collider_mode
        self._robot_col_geoms = tuple(robot_col_geoms)
        self._wall_col_geoms = tuple(wall_col_geoms)
        self._human_col_geoms = {
            aid: tuple(gids) for aid, gids in human_col_geoms.items()
        }
        self._last_contact_details = ()
        self._actuator_ids = list(actuator_ids)
        self._visuals = visuals
        self._metadata = self._rng = None
        return collision

    def _native(self) -> tuple[mujoco.MjModel, mujoco.MjData]:
        if self._model is None or self._data is None:
            raise SimulationError("MuJoCo model is not loaded")
        return self._model, self._data

    def _min_geom_set_distance(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        geoms_a: tuple[int, ...],
        geoms_b: tuple[int, ...],
        *,
        distmax: float = 10.0,
    ) -> tuple[float, int, int]:
        """Exact minimum 3D signed distance via mj_geomDistance with sphere-bound pruning."""
        best = float(distmax)
        best_a, best_b = -1, -1
        xpos = data.geom_xpos
        rbound = model.geom_rbound
        for ga in geoms_a:
            pa = xpos[ga]
            ra = float(rbound[ga])
            for gb in geoms_b:
                pb = xpos[gb]
                dx = float(pa[0] - pb[0])
                dy = float(pa[1] - pb[1])
                dz = float(pa[2] - pb[2])
                lb = (dx * dx + dy * dy + dz * dz) ** 0.5 - ra - float(rbound[gb])
                if lb >= best:
                    continue
                cap = max(best, 0.05)
                d = float(mujoco.mj_geomDistance(model, data, ga, gb, cap, None))
                if d < best:
                    best = d
                    best_a, best_b = ga, gb
        return best, best_a, best_b

    def _geoms_penetrate_any(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        geoms_a: tuple[int, ...],
        geoms_b: tuple[int, ...],
        *,
        tol: float = GEOMETRY_TOLERANCE_M,
    ) -> bool:
        """Fast early-exit penetration check (True iff signed distance < -tol).

        The bounding-sphere prefilter is evaluated for all pairs at once (D-ENV C1): the same
        float64 operations in the same order as the former per-pair loop, and the surviving
        pairs are checked with ``mj_geomDistance`` in the same (a-major) order, so the result
        is identical."""
        if not geoms_a or not geoms_b:
            return False
        ia = np.asarray(geoms_a, dtype=np.intp)
        ib = np.asarray(geoms_b, dtype=np.intp)
        xpos = data.geom_xpos
        rbound = model.geom_rbound
        pa, pb = xpos[ia], xpos[ib]
        dx = pa[:, None, 0] - pb[None, :, 0]
        dy = pa[:, None, 1] - pb[None, :, 1]
        dz = pa[:, None, 2] - pb[None, :, 2]
        limit = rbound[ia][:, None] + rbound[ib][None, :] + 0.02
        near = ~(dx * dx + dy * dy + dz * dz > limit * limit)
        for i, j in zip(*np.nonzero(near), strict=True):
            d = float(mujoco.mj_geomDistance(model, data, int(ia[i]), int(ib[j]), 0.05, None))
            if d < -tol:
                return True
        return False

    def _articulated_actor_clear(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        actor_id: str,
        *,
        tol: float = GEOMETRY_TOLERANCE_M,
    ) -> bool:
        """Check whether an articulated human clears all static walls and peer humans."""
        my_geoms = self._human_col_geoms.get(actor_id, ())
        if not my_geoms:
            return True
        if self._geoms_penetrate_any(model, data, my_geoms, self._wall_col_geoms, tol=tol):
            return False
        for other_id, other_geoms in self._human_col_geoms.items():
            if other_id == actor_id or not other_geoms:
                continue
            if self._geoms_penetrate_any(model, data, my_geoms, other_geoms, tol=tol):
                return False
        return True

    def measure_pose_dependent_clearance(
        self, *, distmax: float = 10.0
    ) -> tuple[Clearance, dict[str, Any]]:
        """Compute 3D signed clearances and closest geom pairs via native mj_geomDistance."""
        model, data = self._native()
        rw_d, rw_a, rw_b = self._min_geom_set_distance(
            model, data, self._robot_col_geoms, self._wall_col_geoms, distmax=distmax
        )
        all_human_geoms = tuple(
            gid for gids in self._human_col_geoms.values() for gid in gids
        )
        rh_d: float | None = None
        rh_pair: tuple[str, str] | None = None
        if all_human_geoms:
            d, ga, gb = self._min_geom_set_distance(
                model, data, self._robot_col_geoms, all_human_geoms, distmax=distmax
            )
            rh_d = d
            if ga >= 0 and gb >= 0:
                rh_pair = (self._geom_names[ga], self._geom_names[gb])

        hw_d: float | None = None
        hw_pair: tuple[str, str] | None = None
        if all_human_geoms and self._wall_col_geoms:
            d, ga, gb = self._min_geom_set_distance(
                model, data, all_human_geoms, self._wall_col_geoms, distmax=distmax
            )
            hw_d = d
            if ga >= 0 and gb >= 0:
                hw_pair = (self._geom_names[ga], self._geom_names[gb])

        hh_d: float | None = None
        hh_pair: tuple[str, str] | None = None
        human_ids = tuple(self._human_col_geoms)
        if len(human_ids) >= 2:
            best_hh = float(distmax)
            best_a, best_b = -1, -1
            for id_a, id_b in combinations(human_ids, 2):
                d, ga, gb = self._min_geom_set_distance(
                    model,
                    data,
                    self._human_col_geoms[id_a],
                    self._human_col_geoms[id_b],
                    distmax=best_hh,
                )
                if d < best_hh:
                    best_hh = d
                    best_a, best_b = ga, gb
            hh_d = best_hh
            if best_a >= 0 and best_b >= 0:
                hh_pair = (self._geom_names[best_a], self._geom_names[best_b])

        per_human: dict[str, dict[str, Any]] = {}
        for aid, gids in self._human_col_geoms.items():
            if not gids:
                continue
            d_r, ga_r, gb_r = self._min_geom_set_distance(
                model, data, self._robot_col_geoms, gids, distmax=distmax
            )
            d_w, ga_w, gb_w = self._min_geom_set_distance(
                model, data, gids, self._wall_col_geoms, distmax=distmax
            )
            per_human[aid] = {
                "robot_human_m": d_r,
                "robot_human_penetration_m": max(0.0, -d_r),
                "robot_human_closest_geoms": (
                    (self._geom_names[ga_r], self._geom_names[gb_r])
                    if ga_r >= 0 and gb_r >= 0
                    else None
                ),
                "human_wall_m": d_w,
                "human_wall_penetration_m": max(0.0, -d_w),
                "human_wall_closest_geoms": (
                    (self._geom_names[ga_w], self._geom_names[gb_w])
                    if ga_w >= 0 and gb_w >= 0
                    else None
                ),
            }

        clearance = Clearance(
            robot_wall_m=rw_d,
            robot_human_m=rh_d,
            human_wall_m=hw_d,
            human_human_m=hh_d,
        )
        details = {
            "collider_mode": self._human_collider_mode,
            "robot_wall_closest_geoms": (
                (self._geom_names[rw_a], self._geom_names[rw_b])
                if rw_a >= 0 and rw_b >= 0
                else None
            ),
            "robot_human_closest_geoms": rh_pair,
            "human_wall_closest_geoms": hw_pair,
            "human_human_closest_geoms": hh_pair,
            "per_human": per_human,
        }
        return clearance, details

    def measure_clearance(self) -> Clearance:
        """Return native 3D signed clearances for the current MuJoCo state."""
        clearance, _ = self.measure_pose_dependent_clearance()
        return clearance

    def export_human_collider_primitives(self) -> tuple[dict[str, Any], ...]:
        """Export active world-frame human collider primitives for pose-dependent GT BEV."""
        model, data = self._native()
        type_map = {
            int(mujoco.mjtGeom.mjGEOM_BOX): "box",
            int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule",
            int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
            int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
        }
        primitives: list[dict[str, Any]] = []
        for aid, gids in self._human_col_geoms.items():
            for gid in gids:
                gtype = type_map.get(int(model.geom_type[gid]))
                if gtype is None:
                    continue
                primitives.append(
                    {
                        "actor_id": aid,
                        "geom_name": self._geom_names[gid],
                        "type": gtype,
                        "pos": data.geom_xpos[gid].copy(),
                        "mat": data.geom_xmat[gid].reshape(3, 3).copy(),
                        "size": model.geom_size[gid].copy(),
                    }
                )
        return tuple(primitives)

    def measure_human_lateral_widths(
        self, axis_xy: tuple[float, float] = (0.0, 1.0)
    ) -> dict[str, dict[str, float]]:
        """Exact projected span of each human's active colliders along a world XY unit axis."""
        model, data = self._native()
        ax, ay = float(axis_xy[0]), float(axis_xy[1])
        norm = hypot(ax, ay)
        if norm <= 1e-12:
            raise ValueError("axis_xy must be non-zero")
        n = np.array([ax / norm, ay / norm, 0.0], dtype=np.float64)
        out: dict[str, dict[str, float]] = {}
        for aid, gids in self._human_col_geoms.items():
            if not gids:
                continue
            lo = float("inf")
            hi = float("-inf")
            for gid in gids:
                pos = data.geom_xpos[gid]
                axes = data.geom_xmat[gid].reshape(3, 3)
                size = model.geom_size[gid]
                kind = int(model.geom_type[gid])
                u, v, w = n @ axes
                if kind == int(mujoco.mjtGeom.mjGEOM_BOX):
                    rad = abs(u) * size[0] + abs(v) * size[1] + abs(w) * size[2]
                elif kind == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
                    rad = size[0] + abs(w) * size[1]
                elif kind == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
                    rad = hypot(u, v) * size[0] + abs(w) * size[1]
                elif kind == int(mujoco.mjtGeom.mjGEOM_SPHERE):
                    rad = size[0]
                else:
                    continue
                c = float(n @ pos)
                lo = min(lo, c - float(rad))
                hi = max(hi, c + float(rad))
            out[aid] = {
                "min_m": lo,
                "max_m": hi,
                "width_m": hi - lo,
                "half_width_m": 0.5 * (hi - lo),
            }
        return out

    def reset(
        self,
        scene: BuiltWorld,
        metadata: EpisodeMetadata,
        engine_seed: int,
        sensor_seeds: tuple[SensorSeed, ...],
    ) -> AdapterSnapshot:
        model, data = self._native()
        self._metadata = None
        self._last_contact_details = ()
        mujoco.mj_resetData(model, data)
        self._rng = Random(engine_seed)
        mujoco.mj_forward(model, data)
        self._expected_human_pos = model.body_pos[self._human_body_ids].copy()
        self._expected_human_quat = model.body_quat[self._human_body_ids].copy()
        self._human_velocities = np.zeros((len(self._humans), 2))
        if self._human_motion_enabled:
            self._visuals.reset_animation()
            self._visuals.update(
                model,
                data,
                0.0,
                speeds_mps={spawn.entity_id: 0.0 for spawn, _ in self._humans},
                yaw_offsets_rad=self._human_yaw_offsets or None,
                clip_overrides=self._human_clip_overrides or None,
            )
            if self._human_collider_mode == "articulated":
                mujoco.mj_forward(model, data)
                if self._enforce_articulated_guard and any(
                    not self._articulated_actor_clear(model, data, spawn.entity_id)
                    for spawn, _ in self._humans
                ):
                    raise SimulationError(
                        "initial articulated human footprint overlaps solid geometry"
                    )
            elif any(
                not self._collision.contains(x, y, radius)
                for (x, y, _), radius in zip(
                    self._expected_human_pos, self._human_radii, strict=True
                )
            ):
                raise SimulationError(
                    "initial human footprint lies outside compiled free space"
                )
        else:
            self._visuals.update(
                model,
                data,
                0.0,
                yaw_offsets_rad=self._human_yaw_offsets or None,
                clip_overrides=self._human_clip_overrides or None,
            )
            if self._human_collider_mode == "articulated":
                mujoco.mj_forward(model, data)
        self._check_state(data, 0)
        self._check_human_pose(data)
        self._metadata = metadata
        truth = self._extract(metadata.stamp(0))
        samples, clean_depth, clean_lidar = [], [], []
        clean_imu, clean_enc, clean_odom = [], [], []
        frames = [WORLD_FRAME, ROBOT_BASE_FRAME]
        if scene.depth_camera is not None:
            if self._depth is None:
                self._depth = D435iCapture(
                    model,
                    f"{scene.scene.robot.entity_id}/depth_camera",
                    scene.depth_camera,
                    context=self._depth_context,
                )
            sample, clean = self._depth.capture(model, data, 0)
            samples.append(sample)
            clean_depth.append(clean)
            frames.append(DEPTH_FRAME_ID)
        if scene.lidar is not None:
            if self._lidar is None:
                self._lidar = Lidar2DCapture(
                    model,
                    f"{scene.scene.robot.entity_id}/base_scan_origin",
                    scene.lidar,
                )
            lidar_sample, clean_scan = self._lidar.capture(model, data, 0)
            samples.append(lidar_sample)
            clean_lidar.append(clean_scan)
            frames.append(LIDAR_FRAME_ID)
        if scene.imu is not None:
            if self._imu is None:
                self._imu = ImuCapture(
                    model,
                    f"{scene.scene.robot.entity_id}/imu_link_origin",
                    scene.imu,
                )
            imu_sample, imu_clean = self._imu.capture(model, data, 0)
            samples.append(imu_sample)
            clean_imu.append(imu_clean)
            frames.append(IMU_FRAME_ID)
        if scene.wheel_encoder is not None:
            if self._wheel_encoder is None:
                self._wheel_encoder = WheelEncoderCapture(
                    model,
                    scene.scene.robot.entity_id,
                    self._drive,
                    scene.wheel_encoder,
                )
            enc_sample, enc_clean = self._wheel_encoder.capture(data, 0)
            samples.append(enc_sample)
            clean_enc.append(enc_clean)
        if scene.odometry is not None:
            if scene.wheel_encoder is None:
                raise ConfigurationError("odometry requires wheel_encoder")
            if self._odometry is None:
                self._odometry = OdometryCapture(
                    model,
                    self._robot_body,
                    self._drive,
                    scene.odometry,
                    scene.wheel_encoder,
                    scene.imu,
                )
            odom_sample, odom_clean = self._odometry.reset_and_capture(model, data)
            samples.append(odom_sample)
            clean_odom.append(odom_clean)
            frames.append(ODOMETRY_FRAME_ID)
        if not samples:
            return AdapterSnapshot(truth)
        return AdapterSnapshot(
            truth,
            tuple(samples),
            tuple(frames),
            tuple(clean_depth),
            tuple(clean_lidar),
            tuple(clean_imu),
            tuple(clean_enc),
            tuple(clean_odom),
            (truth,) if self._capture_truth and (clean_depth or clean_lidar) else (),
        )

    @staticmethod
    def _check_state(data: mujoco.MjData, time_ns: int) -> None:
        time_s = time_ns / NS_PER_SECOND
        if (
            not np.isfinite(data.time)
            or abs(data.time - time_s) > max(1e-9, time_s * 1e-10)
            or any(data.warning[warning].number for warning in _BAD_WARNINGS)
            or not all(
                np.isfinite(values).all()
                for values in (
                    data.qpos,
                    data.qvel,
                    data.qacc,
                    data.mocap_pos,
                    data.mocap_quat,
                )
            )
        ):
            raise SimulationError(f"invalid MuJoCo state or clock at {time_ns} ns")

    def _check_human_pose(self, data: mujoco.MjData) -> None:
        # Check only physical roots. Quaternius bones animate separately.
        if not (
            np.array_equal(
                data.mocap_pos[self._human_mocap_ids], self._expected_human_pos
            )
            and np.array_equal(
                data.mocap_quat[self._human_mocap_ids], self._expected_human_quat
            )
            and np.allclose(
                data.xpos[self._human_body_ids],
                self._expected_human_pos,
                atol=GEOMETRY_TOLERANCE_M,
                rtol=0,
            )
        ):
            mode = "kinematic" if self._human_motion_enabled else "stationary"
            raise SimulationError(
                f"{mode} human mocap pose changed outside its commanded motion"
            )

    @staticmethod
    def _yaw(data: mujoco.MjData, body_id: int) -> float:
        orientation = data.xmat[body_id]
        return wrap_yaw(atan2(float(orientation[3]), float(orientation[0])))

    def _extract(self, stamp: SnapshotMetadata) -> GroundTruthState:
        model, data = self._native()
        velocity = np.empty(6, dtype=np.float64)

        def read(body_id: int) -> tuple[Pose2D, float, float, float]:
            x, y = map(float, data.xpos[body_id, :2])
            mujoco.mj_objectVelocity(
                model, data, mujoco.mjtObj.mjOBJ_XBODY, body_id, velocity, 0
            )
            return (
                Pose2D(x, y, self._yaw(data, body_id)),
                float(velocity[3]),
                float(velocity[4]),
                float(velocity[2]),
            )

        pose, vx, vy, wz = read(self._robot_body)
        c, s = cos(pose.yaw), sin(pose.yaw)
        robot = RobotState(
            self._registry.robot,
            pose,
            Twist2D(c * vx + s * vy, -s * vx + c * vy, wz),
            stamp.timestamp,
        )
        humans = []
        for (spawn, body_id), (vx, vy) in zip(
            self._humans, self._human_velocities, strict=True
        ):
            x, y = map(float, data.xpos[body_id, :2])
            humans.append(
                HumanState(
                    spawn.entity_id,
                    Pose2D(x, y, self._yaw(data, body_id)),
                    Velocity2D(float(vx), float(vy)),
                    spawn.goal,
                    stamp.timestamp,
                )
            )
        return GroundTruthState(stamp, robot, tuple(humans))

    def _contact_pairs(
        self, data: mujoco.MjData, *, time_ns: int | None = None, details: list[dict[str, Any]] | None = None
    ) -> set[tuple[str, str]]:
        pairs: set[tuple[str, str]] = set()
        for contact in data.contact:
            if (
                contact.efc_address < 0
                or contact.dist > 0
                or contact.geom1 < 0
                or contact.geom2 < 0
            ):
                continue
            a, b = (
                self._geom_entities[contact.geom1],
                self._geom_entities[contact.geom2],
            )
            if a is not None and b is not None and a != b:
                first, second = sorted((a, b))
                pairs.add((first, second))
                if details is not None:
                    details.append(
                        {
                            "time_ns": time_ns,
                            "geom1": self._geom_names[contact.geom1],
                            "geom2": self._geom_names[contact.geom2],
                            "entity1": a,
                            "entity2": b,
                            "dist_m": float(contact.dist),
                        }
                    )
        return pairs

    def _step_articulated_humans(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        time_s: float,
        physics_dt_s: float,
        deltas: np.ndarray,
        target_quat: np.ndarray,
    ) -> bool:
        """Per-actor pose-dependent motion guard updating articulated bones every 2 ms substep.

        Returns the IDs of the humans whose commanded motion was blocked at this substep.
        """
        blocked_ids: list[str] = []
        for index, (spawn, _) in enumerate(self._humans):
            aid = spawn.entity_id
            mocap_id = self._human_mocap_ids[index]
            bone_ids = self._visuals.actor_bone_mocap_ids(aid)
            prev_root_pos = data.mocap_pos[mocap_id].copy()
            prev_root_quat = data.mocap_quat[mocap_id].copy()
            prev_bones_pos = (
                data.mocap_pos[bone_ids].copy() if bone_ids is not None else None
            )
            prev_bones_quat = (
                data.mocap_quat[bone_ids].copy() if bone_ids is not None else None
            )
            prev_anim = self._visuals.snapshot_actor_state(aid)

            actor_moving = bool(np.any(deltas[index]))
            yaw_off = float(self._human_yaw_offsets.get(aid, 0.0))
            clip_ov = self._human_clip_overrides.get(aid)

            if self._human_motion_enabled:
                cand_pos = self._expected_human_pos[index].copy()
                cand_quat = self._expected_human_quat[index].copy()
                cand_speed = 0.0
                if actor_moving:
                    cand_pos[:2] += deltas[index]
                    cand_quat = target_quat[index]
                    cand_speed = hypot(
                        float(deltas[index, 0]), float(deltas[index, 1])
                    ) / physics_dt_s
                data.mocap_pos[mocap_id] = cand_pos
                data.mocap_quat[mocap_id] = cand_quat
                mujoco.mj_kinematics(model, data)
                self._visuals.update_actor(
                    model,
                    data,
                    aid,
                    time_s,
                    speed_mps=cand_speed,
                    dt_s=physics_dt_s,
                    yaw_offset_rad=yaw_off,
                    clip_override=clip_ov,
                    run_kinematics=True,
                )
                if not self._enforce_articulated_guard or self._articulated_actor_clear(
                    model, data, aid
                ):
                    self._expected_human_pos[index] = cand_pos
                    self._expected_human_quat[index] = cand_quat
                    continue

                # Candidate move/pose overlaps wall or another human -> block translation.
                if actor_moving:
                    blocked_ids.append(aid)
                data.mocap_pos[mocap_id] = prev_root_pos
                data.mocap_quat[mocap_id] = prev_root_quat
                self._visuals.restore_actor_state(aid, prev_anim)
                mujoco.mj_kinematics(model, data)

                # Try updating stationary idle animation at the reverted root pose;
                # if even an arm swing penetrates a tight wall, freeze bones at last valid pose.
                self._visuals.update_actor(
                    model,
                    data,
                    aid,
                    time_s,
                    speed_mps=0.0,
                    dt_s=physics_dt_s,
                    yaw_offset_rad=yaw_off,
                    clip_override=clip_ov,
                    run_kinematics=True,
                )
                if not self._articulated_actor_clear(model, data, aid):
                    if bone_ids is not None:
                        data.mocap_pos[bone_ids] = prev_bones_pos
                        data.mocap_quat[bone_ids] = prev_bones_quat
                    self._visuals.restore_actor_state(aid, prev_anim)
                    mujoco.mj_kinematics(model, data)
            else:
                self._visuals.update_actor(
                    model,
                    data,
                    aid,
                    time_s,
                    speed_mps=None,
                    dt_s=physics_dt_s,
                    yaw_offset_rad=yaw_off,
                    clip_override=clip_ov,
                    run_kinematics=True,
                )
        return tuple(blocked_ids)

    def advance(self, limited: MotionBatch) -> AdapterStepResult:
        model, data = self._native()
        if self._metadata is None:
            raise SimulationError("reset must precede advance")
        episode = self._metadata.config
        start = limited.stamp.timestamp
        if limited.stamp != self._metadata.stamp(start.tick):
            raise ContractError("adapter commands must match the current episode stamp")
        if limited.entity_ids != (self._registry.robot, *self._registry.humans):
            raise ContractError("adapter commands must match the configured actor IDs")
        if not self._human_motion_enabled and any(
            motion.velocity.linear_x != 0 or motion.velocity.linear_y != 0
            for motion in limited.humans
        ):
            raise ContractError("stationary adapter requires zero human velocity")
        end = self._metadata.stamp(start.tick + 1)
        self._check_state(data, start.time_ns)
        self._check_human_pose(data)
        data.ctrl[self._actuator_ids] = self._drive.wheel_speeds(limited.robot.velocity)
        physics_dt_s = episode.physics_dt_ns / NS_PER_SECOND
        deltas = (
            np.asarray(
                [
                    (motion.velocity.linear_x, motion.velocity.linear_y)
                    for motion in limited.humans
                ],
                dtype=float,
            ).reshape(-1, 2)
            * physics_dt_s
        )
        moving = bool(np.any(deltas))
        target_quat = self._expected_human_quat.copy()
        if moving:
            for index, ((_, body_id), motion) in enumerate(
                zip(self._humans, limited.humans, strict=True)
            ):
                if np.any(deltas[index]):
                    half = (
                        heading_from_velocity(motion.velocity, self._yaw(data, body_id))
                        / 2
                    )
                    target_quat[index] = (cos(half), 0, 0, sin(half))
        initial_xy = data.xpos[self._human_body_ids, :2].copy()
        before_xy = initial_xy
        previous_yaw = self._yaw(data, self._robot_body)
        delta_yaw = 0.0
        contacts = []
        contact_details: list[dict[str, Any]] = []
        samples, clean_frames, clean_scans = [], [], []
        clean_imu, clean_enc, clean_odom = [], [], []
        capture_truth = []
        depth = self._depth
        lidar = self._lidar
        imu = self._imu
        wheel_encoder = self._wheel_encoder
        odometry = self._odometry
        blocked = 0
        blocked_by_actor: dict[str, int] = {}
        visual_time_ns = start.time_ns
        visual_xy = initial_xy
        articulated = self._human_collider_mode == "articulated"
        for offset in range(
            episode.physics_dt_ns, episode.control_dt_ns + 1, episode.physics_dt_ns
        ):
            time_ns = start.time_ns + offset
            time_s = time_ns / NS_PER_SECOND
            if articulated:
                held = self._step_articulated_humans(
                    model, data, time_s, physics_dt_s, deltas, target_quat
                )
                if held:
                    blocked += 1
                    for actor_id in held:
                        blocked_by_actor[actor_id] = blocked_by_actor.get(actor_id, 0) + 1
            elif moving:
                positions = self._expected_human_pos.copy()
                positions[:, :2] += deltas
                if self._collision.human_paths_clear(
                    tuple(map(tuple, before_xy)),
                    tuple(map(tuple, positions[:, :2])),
                    self._human_radii,
                ):
                    data.mocap_pos[self._human_mocap_ids] = positions
                    data.mocap_quat[self._human_mocap_ids] = target_quat
                    self._expected_human_pos = positions
                    self._expected_human_quat = target_quat
                else:
                    # The fixed-cylinder check is joint: every moving human is held back.
                    blocked += 1
                    for index, (spawn, _) in enumerate(self._humans):
                        if np.any(deltas[index]):
                            actor_id = spawn.entity_id
                            blocked_by_actor[actor_id] = blocked_by_actor.get(actor_id, 0) + 1
            mujoco.mj_step(model, data)
            pairs = self._contact_pairs(data, time_ns=time_ns, details=contact_details)
            mujoco.mj_forward(model, data)
            self._check_state(data, time_ns)
            if self._human_motion_enabled:
                self._check_human_pose(data)
                after_xy = data.xpos[self._human_body_ids, :2]
                self._human_velocities = (after_xy - before_xy) / physics_dt_s
                before_xy = after_xy
            yaw = self._yaw(data, self._robot_body)
            delta_yaw += wrap_yaw(yaw - previous_yaw)
            previous_yaw = yaw
            contacts.extend(
                contact_events(
                    pairs
                    | self._contact_pairs(
                        data, time_ns=time_ns, details=contact_details
                    ),
                    self._registry,
                    time_ns,
                )
            )
            capture_due = (
                depth is not None
                and depth.profile.captures_through(time_ns)
                > depth.profile.captures_through(time_ns - episode.physics_dt_ns)
            )
            if not articulated and (capture_due or time_ns == end.timestamp.time_ns):
                if self._human_motion_enabled:
                    dt_s = (time_ns - visual_time_ns) / NS_PER_SECOND
                    speeds = {
                        spawn.entity_id: hypot(dx, dy) / dt_s
                        for (spawn, _), (dx, dy) in zip(
                            self._humans, before_xy - visual_xy, strict=True
                        )
                    }
                    self._visuals.update(
                        model,
                        data,
                        time_s,
                        speeds_mps=speeds,
                        dt_s=dt_s,
                        yaw_offsets_rad=self._human_yaw_offsets or None,
                        clip_overrides=self._human_clip_overrides or None,
                    )
                    visual_time_ns, visual_xy = time_ns, before_xy
                else:
                    self._visuals.update(
                        model,
                        data,
                        time_s,
                        yaw_offsets_rad=self._human_yaw_offsets or None,
                        clip_overrides=self._human_clip_overrides or None,
                    )
            if capture_due:
                sample, clean = depth.capture(model, data, time_ns)
                samples.append(sample)
                clean_frames.append(clean)
            lidar_due = lidar is not None and time_ns % lidar.profile.period_ns == 0
            if lidar_due:
                lidar_sample, clean_scan = lidar.capture(model, data, time_ns)
                samples.append(lidar_sample)
                clean_scans.append(clean_scan)
            if self._capture_truth and (capture_due or lidar_due):
                capture_stamp = replace(
                    end, timestamp=Timestamp(time_ns // episode.physics_dt_ns, time_ns)
                )
                capture_truth.append(self._extract(capture_stamp))
            if imu is not None and time_ns % imu.profile.period_ns == 0:
                imu_sample, imu_clean = imu.capture(model, data, time_ns)
                samples.append(imu_sample)
                clean_imu.append(imu_clean)
            if (
                wheel_encoder is not None
                and time_ns % wheel_encoder.profile.period_ns == 0
            ):
                enc_sample, enc_clean = wheel_encoder.capture(data, time_ns)
                samples.append(enc_sample)
                clean_enc.append(enc_clean)
            if odometry is not None and time_ns % odometry.profile.period_ns == 0:
                if wheel_encoder is None or wheel_encoder.last_measured is None:
                    raise SimulationError(
                        "odometry requires a preceding wheel_encoder measurement"
                    )
                gyro_z = (
                    float(imu.last_measured[5])
                    if (imu is not None and imu.last_measured is not None)
                    else None
                )
                odom_sample, odom_clean = odometry.capture(
                    model,
                    data,
                    time_ns,
                    measured_wheels_radps=wheel_encoder.last_measured,
                    measured_gyro_z_radps=gyro_z,
                )
                samples.append(odom_sample)
                clean_odom.append(odom_clean)
        self._last_contact_details = tuple(contact_details)
        self._check_human_pose(data)
        truth = self._extract(end)
        frames = [WORLD_FRAME, ROBOT_BASE_FRAME]
        if depth is not None:
            frames.append(DEPTH_FRAME_ID)
        if lidar is not None:
            frames.append(LIDAR_FRAME_ID)
        if imu is not None:
            frames.append(IMU_FRAME_ID)
        if odometry is not None:
            frames.append(ODOMETRY_FRAME_ID)
        has_sensors = any(
            sensor is not None
            for sensor in (depth, lidar, imu, wheel_encoder, odometry)
        )
        snapshot = (
            AdapterSnapshot(
                truth,
                tuple(samples),
                tuple(frames),
                tuple(clean_frames),
                tuple(clean_scans),
                tuple(clean_imu),
                tuple(clean_enc),
                tuple(clean_odom),
                tuple(capture_truth),
            )
            if has_sensors
            else AdapterSnapshot(truth)
        )
        return AdapterStepResult(
            snapshot,
            delta_yaw,
            tuple(contacts),
            blocked,
            tuple(sorted(blocked_by_actor.items())),
        )

    def close(self) -> None:
        if self._depth is not None:
            self._depth.close()
            self._depth = None
        self._lidar = None
        self._imu = None
        self._wheel_encoder = None
        self._odometry = None
        self._data = self._model = self._metadata = self._rng = None
        self._visuals = None
        self._robot_col_geoms = ()
        self._wall_col_geoms = ()
        self._human_col_geoms = {}
        self._geom_names = ()
        self._last_contact_details = ()
