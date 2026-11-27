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
        # Group 2 (robot collision/housing) is excluded when exclude_robot_self_geoms=True so
        # rays originate cleanly inside the scanner housing without hitting the mount shell.
        self._geomgroup = np.array(
            [1, 1, 0 if profile.exclude_robot_self_geoms else 1, 1, 0, 0],
            dtype=np.uint8,
        )
        self._body_exclude = (
            int(model.site_bodyid[self._site_id])
            if profile.exclude_robot_self_geoms
            else -1
        )
        self._geomid = np.empty(profile.num_rays, dtype=np.int32)
        self._dist = np.empty(profile.num_rays, dtype=np.float64)
        self.last_hit_geom_ids: tuple[int, ...] = ()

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

        raw = np.where(self._geomid >= 0, self._dist, -1.0)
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
