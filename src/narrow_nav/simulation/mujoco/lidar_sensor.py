"""Native MuJoCo 2D LiDAR raycasting anchored at the robot's base_scan_origin site."""

import mujoco
import numpy as np

from narrow_nav.core.observations import SensorObservation
from narrow_nav.core.states import CleanLidarScan

from ..lidar_config import LIDAR_FRAME_ID, LIDAR_SENSOR_ID, LidarConfig
from ..lidar_noise import LidarNoiseModel
from .depth_camera import _payload


class Lidar2DCapture:
    """Cast planar rays via mujoco.mj_multiRay in the mounting site's XY plane."""

    def __init__(
        self,
        model: mujoco.MjModel,
        site_name: str,
        profile: LidarConfig,
    ) -> None:
        self._site_id = model.site(site_name).id
        self.profile = profile
        self.noise = LidarNoiseModel(profile)
        angles = profile.angle_min_rad + (
            np.arange(profile.num_rays, dtype=np.float64) * profile.angle_increment_rad
        )
        self._dirs_local = np.column_stack(
            (np.cos(angles), np.sin(angles), np.zeros_like(angles))
        )
        # Group 0: floor, Group 1: static walls/obstacles, Group 3: physical human colliders.
        # Always exclude the scanner's own body (`base_scan`) so rays originate cleanly inside
        # the LiDAR housing. When `exclude_robot_self_geoms=False`, Group 2 is enabled so robot
        # structural pillars (e.g. the four 4 mm camera mast rods crossing the scan plane) cast
        # physically accurate blind zones; with `mask_robot_self_hits=True`, those blocked rays
        # are masked to invalid/no-return (0.0, valid=False) like ROS laser_filters.
        self._lidar_body_id = int(model.site_bodyid[self._site_id])
        self._robot_root_body_id = int(model.body_rootid[self._lidar_body_id])
        self._robot_self_geom_ids = np.array(
            [
                geom_id
                for geom_id in range(model.ngeom)
                if int(model.body_rootid[int(model.geom_bodyid[geom_id])])
                == self._robot_root_body_id
                and int(model.geom_bodyid[geom_id]) != self._lidar_body_id
            ],
            dtype=np.int32,
        )
        self._geomgroup = np.array(
            [1, 1, 0 if profile.exclude_robot_self_geoms else 1, 1, 0, 0],
            dtype=np.uint8,
        )
        self._body_exclude = self._lidar_body_id
        self._geomid = np.empty(profile.num_rays, dtype=np.int32)
        self._dist = np.empty(profile.num_rays, dtype=np.float64)
        self.last_hit_geom_ids: tuple[int, ...] = ()
        self.last_self_occluded_ray_indices: tuple[int, ...] = ()

    def capture(
        self, model: mujoco.MjModel, data: mujoco.MjData, time_ns: int
    ) -> tuple[SensorObservation, CleanLidarScan]:
        origin = np.ascontiguousarray(data.site_xpos[self._site_id], dtype=np.float64)
        rot = data.site_xmat[self._site_id].reshape(3, 3)
        dirs_world = np.ascontiguousarray(self._dirs_local @ rot.T, dtype=np.float64).ravel()

        mujoco.mj_multiRay(
            model,
            data,
            origin,
            dirs_world,
            self._geomgroup,
            True,
            self._body_exclude,
            self._geomid,
            self._dist,
            None,
            self.profile.num_rays,
            self.profile.max_range_m,
        )
        self.last_hit_geom_ids = tuple(int(g) for g in self._geomid)
        if not self.profile.exclude_robot_self_geoms and self._robot_self_geom_ids.size:
            self_hit_mask = np.isin(self._geomid, self._robot_self_geom_ids)
        else:
            self_hit_mask = np.zeros(self.profile.num_rays, dtype=bool)
        self.last_self_occluded_ray_indices = tuple(
            int(i) for i in np.flatnonzero(self_hit_mask)
        )

        raw = np.where(self._geomid >= 0, self._dist, -1.0)
        if self.profile.mask_robot_self_hits and self_hit_mask.any():
            raw = np.where(self_hit_mask, -1.0, raw)
        clean_ranges, clean_valid = self.noise.clean(raw)
        measured_ranges, measured_valid = self.noise.apply(clean_ranges)
        index = time_ns // self.profile.period_ns
        available_ns = time_ns + self.profile.latency_ns

        sample = SensorObservation(
            sensor_id=LIDAR_SENSOR_ID,
            source="lidar_2d_noisy" if self.profile.noise.enabled else "lidar_2d_ideal",
            frame_id=LIDAR_FRAME_ID,
            sample_index=index,
            capture_time_ns=time_ns,
            available_time_ns=available_ns,
            payload=_payload(measured_ranges, measured_valid),
        )
        clean_scan = CleanLidarScan(
            index, time_ns, LIDAR_FRAME_ID, _payload(clean_ranges, clean_valid)
        )
        return sample, clean_scan
