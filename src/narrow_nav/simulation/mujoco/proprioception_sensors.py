"""Native MuJoCo IMU, wheel encoder, and sensor-only odometry capture."""

from __future__ import annotations

from math import atan2, cos, sin

import mujoco
import numpy as np

from narrow_nav.core.geometry import wrap_yaw
from narrow_nav.core.observations import SensorObservation, SensorPayload
from narrow_nav.core.states import (
    CleanImuSample,
    CleanOdometryReference,
    CleanWheelEncoderSample,
)
from narrow_nav.core.types import NS_PER_SECOND

from ..proprioception_config import (
    IMU_FRAME_ID,
    IMU_SENSOR_ID,
    ODOMETRY_FRAME_ID,
    ODOMETRY_SENSOR_ID,
    WHEEL_ENCODER_FRAME_ID,
    WHEEL_ENCODER_SENSOR_ID,
    ImuConfig,
    OdometryConfig,
    WheelEncoderConfig,
)
from ..proprioception_models import (
    ImuNoiseModel,
    OdometryEstimator,
    WheelEncoderNoiseModel,
)
from ..robot_controller import DriveProfile


def _flat_payload(values: np.ndarray, *, with_mask: bool = True) -> SensorPayload:
    vals = tuple(float(v) for v in values.ravel())
    mask = tuple(True for _ in vals) if with_mask else None
    return SensorPayload(values.shape, vals, mask)


class ImuCapture:
    """Read native 6-axis specific force and angular velocity at robot/imu_link_origin."""

    def __init__(
        self, model: mujoco.MjModel, site_name: str, profile: ImuConfig
    ) -> None:
        self._site_id = model.site(site_name).id
        self.profile = profile
        self.noise = ImuNoiseModel(profile)
        self._acc6 = np.empty(6, dtype=np.float64)
        self._vel6 = np.empty(6, dtype=np.float64)
        self._last_capture_ns: int | None = None
        self.last_measured: np.ndarray | None = None

    def reset(self, seed: int) -> None:
        self.noise.reset(seed)
        self._last_capture_ns = None
        self.last_measured = None

    def capture(
        self, model: mujoco.MjModel, data: mujoco.MjData, time_ns: int
    ) -> tuple[SensorObservation, CleanImuSample]:
        mujoco.mj_objectAcceleration(
            model, data, mujoco.mjtObj.mjOBJ_SITE, self._site_id, self._acc6, 1
        )
        mujoco.mj_objectVelocity(
            model, data, mujoco.mjtObj.mjOBJ_SITE, self._site_id, self._vel6, 1
        )
        rot = data.site_xmat[self._site_id].reshape(3, 3)
        # Specific force in imu_link: a_kinematic_local - R^T g_world -> [0, 0, +9.81] at rest.
        specific_force = self._acc6[3:6] - (rot.T @ model.opt.gravity)
        gyro = self._vel6[0:3].copy()
        clean = np.concatenate((specific_force, gyro))

        dt_s = (
            0.0
            if self._last_capture_ns is None
            else (time_ns - self._last_capture_ns) / NS_PER_SECOND
        )
        self._last_capture_ns = time_ns
        measured = self.noise.apply(clean, dt_s)
        self.last_measured = measured

        index = time_ns // self.profile.period_ns
        sample = SensorObservation(
            sensor_id=IMU_SENSOR_ID,
            source="imu_6axis_noisy" if self.profile.noise.enabled else "imu_6axis_ideal",
            frame_id=IMU_FRAME_ID,
            sample_index=index,
            capture_time_ns=time_ns,
            available_time_ns=time_ns + self.profile.latency_ns,
            payload=_flat_payload(measured),
        )
        clean_ref = CleanImuSample(
            index, time_ns, IMU_FRAME_ID, _flat_payload(clean)
        )
        return sample, clean_ref


class WheelEncoderCapture:
    """Read physical hinge joint velocities (data.qvel), distinct from wheel commands."""

    def __init__(
        self,
        model: mujoco.MjModel,
        robot_id: str,
        drive: DriveProfile,
        profile: WheelEncoderConfig,
    ) -> None:
        self._dof_ids = tuple(
            int(model.joint(f"{robot_id}/{name}_axle").dofadr[0])
            for name in drive.wheels
        )
        self.profile = profile
        self.noise = WheelEncoderNoiseModel(profile, len(self._dof_ids))
        self.last_measured: np.ndarray | None = None

    def reset(self, seed: int) -> None:
        self.noise.reset(seed)
        self.last_measured = None

    def capture(
        self, data: mujoco.MjData, time_ns: int
    ) -> tuple[SensorObservation, CleanWheelEncoderSample]:
        clean = np.array(
            [float(data.qvel[dof]) for dof in self._dof_ids], dtype=np.float64
        )
        measured = self.noise.apply(clean)
        self.last_measured = measured

        index = time_ns // self.profile.period_ns
        sample = SensorObservation(
            sensor_id=WHEEL_ENCODER_SENSOR_ID,
            source=(
                "wheel_encoder_noisy"
                if self.profile.noise.enabled
                else "wheel_encoder_ideal"
            ),
            frame_id=WHEEL_ENCODER_FRAME_ID,
            sample_index=index,
            capture_time_ns=time_ns,
            available_time_ns=time_ns + self.profile.latency_ns,
            payload=_flat_payload(measured),
        )
        clean_ref = CleanWheelEncoderSample(
            index, time_ns, WHEEL_ENCODER_FRAME_ID, _flat_payload(clean)
        )
        return sample, clean_ref


class OdometryCapture:
    """Sensor-only EKF odometry plus separate odom-epoch GT reference for QA ATE/RPE."""

    def __init__(
        self,
        model: mujoco.MjModel,
        robot_body_id: int,
        drive: DriveProfile,
        profile: OdometryConfig,
        enc_profile: WheelEncoderConfig,
        imu_profile: ImuConfig | None = None,
    ) -> None:
        self._robot_body_id = robot_body_id
        self.profile = profile
        self.estimator = OdometryEstimator(drive, profile, enc_profile, imu_profile)
        self._origin_world: tuple[float, float, float] | None = None
        self._last_capture_ns: int | None = None
        self._vel6 = np.empty(6, dtype=np.float64)

    def _read_world_pose_and_body_twist(
        self, model: mujoco.MjModel, data: mujoco.MjData
    ) -> tuple[float, float, float, float, float, float]:
        x = float(data.xpos[self._robot_body_id, 0])
        y = float(data.xpos[self._robot_body_id, 1])
        xmat = data.xmat[self._robot_body_id]
        yaw = wrap_yaw(atan2(float(xmat[3]), float(xmat[0])))
        mujoco.mj_objectVelocity(
            model, data, mujoco.mjtObj.mjOBJ_XBODY, self._robot_body_id, self._vel6, 0
        )
        c, s = cos(yaw), sin(yaw)
        vx_w, vy_w, wz = float(self._vel6[3]), float(self._vel6[4]), float(self._vel6[2])
        return x, y, yaw, c * vx_w + s * vy_w, -s * vx_w + c * vy_w, wz

    def _clean_odom_ref(
        self, model: mujoco.MjModel, data: mujoco.MjData, index: int, time_ns: int
    ) -> CleanOdometryReference:
        assert self._origin_world is not None
        x0, y0, yaw0 = self._origin_world
        x, y, yaw, vx_b, vy_b, wz = self._read_world_pose_and_body_twist(model, data)
        dx, dy = x - x0, y - y0
        c0, s0 = cos(yaw0), sin(yaw0)
        x_odom = c0 * dx + s0 * dy
        y_odom = -s0 * dx + c0 * dy
        yaw_odom = wrap_yaw(yaw - yaw0)
        arr = np.array([x_odom, y_odom, yaw_odom, vx_b, vy_b, wz], dtype=np.float64)
        return CleanOdometryReference(
            index, time_ns, ODOMETRY_FRAME_ID, _flat_payload(arr)
        )

    def reset_and_capture(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
    ) -> tuple[SensorObservation, CleanOdometryReference]:
        x0, y0, yaw0, _, _, _ = self._read_world_pose_and_body_twist(model, data)
        self._origin_world = (x0, y0, yaw0)
        self._last_capture_ns = 0
        pose, twist, pose_cov, twist_cov = self.estimator.reset()
        packed = np.concatenate(
            (pose, twist, pose_cov.ravel(), twist_cov.ravel())
        )
        sample = SensorObservation(
            sensor_id=ODOMETRY_SENSOR_ID,
            source="mecanum_ekf_odom",
            frame_id=ODOMETRY_FRAME_ID,
            sample_index=0,
            capture_time_ns=0,
            available_time_ns=self.profile.latency_ns,
            payload=_flat_payload(packed),
        )
        return sample, self._clean_odom_ref(model, data, 0, 0)

    def capture(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        time_ns: int,
        *,
        measured_wheels_radps: np.ndarray,
        measured_gyro_z_radps: float | None,
    ) -> tuple[SensorObservation, CleanOdometryReference]:
        dt_s = (
            0.0
            if self._last_capture_ns is None
            else (time_ns - self._last_capture_ns) / NS_PER_SECOND
        )
        self._last_capture_ns = time_ns
        pose, twist, pose_cov, twist_cov = self.estimator.update(
            measured_wheels_radps,
            dt_s,
            measured_gyro_z_radps=measured_gyro_z_radps,
        )
        packed = np.concatenate(
            (pose, twist, pose_cov.ravel(), twist_cov.ravel())
        )
        index = time_ns // self.profile.period_ns
        sample = SensorObservation(
            sensor_id=ODOMETRY_SENSOR_ID,
            source="mecanum_ekf_odom",
            frame_id=ODOMETRY_FRAME_ID,
            sample_index=index,
            capture_time_ns=time_ns,
            available_time_ns=time_ns + self.profile.latency_ns,
            payload=_flat_payload(packed),
        )
        return sample, self._clean_odom_ref(model, data, index, time_ns)
