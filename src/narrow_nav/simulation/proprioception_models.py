"""Noise models and dead-reckoning EKF odometry estimator (engine-independent).

OdometryEstimator consumes only onboard measurements (wheel encoder
angular velocities and optional IMU gyro Z) and never receives privileged ground
truth poses.
"""

from __future__ import annotations

from math import cos, sin, sqrt

import numpy as np

from narrow_nav.core.geometry import wrap_yaw

from .proprioception_config import ImuConfig, OdometryConfig, WheelEncoderConfig
from .robot_controller import DriveProfile


class ImuNoiseModel:
    """Optional offline IMU bias random walk and Gaussian white noise."""

    def __init__(self, config: ImuConfig) -> None:
        self.config = config
        self._rng: np.random.Generator | None = None
        self._accel_bias = np.zeros(3, dtype=np.float64)
        self._gyro_bias = np.zeros(3, dtype=np.float64)

    def reset(self, seed: int) -> None:
        self._rng = np.random.Generator(np.random.PCG64(seed))
        cfg = self.config.noise
        if cfg.enabled:
            self._accel_bias = self._rng.normal(
                0.0, cfg.accel_bias_init_sigma_mps2, size=3
            )
            self._gyro_bias = self._rng.normal(
                0.0, cfg.gyro_bias_init_sigma_radps, size=3
            )
        else:
            self._accel_bias = np.zeros(3, dtype=np.float64)
            self._gyro_bias = np.zeros(3, dtype=np.float64)

    def apply(self, clean_imu: np.ndarray, dt_s: float) -> np.ndarray:
        if clean_imu.shape != (6,):
            raise ValueError("expected IMU vector of shape (6,)")
        cfg = self.config.noise
        if not cfg.enabled:
            return clean_imu.astype(np.float64, copy=True)
        rng = self._rng
        if rng is None:
            raise RuntimeError("reset IMU noise before applying augmentation")
        if dt_s > 0:
            root_dt = sqrt(dt_s)
            if cfg.accel_bias_walk_sigma > 0:
                self._accel_bias = self._accel_bias + rng.normal(
                    0.0, cfg.accel_bias_walk_sigma * root_dt, size=3
                )
            if cfg.gyro_bias_walk_sigma > 0:
                self._gyro_bias = self._gyro_bias + rng.normal(
                    0.0, cfg.gyro_bias_walk_sigma * root_dt, size=3
                )
        accel_noise = (
            rng.normal(0.0, cfg.accel_sigma_mps2, size=3)
            if cfg.accel_sigma_mps2 > 0
            else 0.0
        )
        gyro_noise = (
            rng.normal(0.0, cfg.gyro_sigma_radps, size=3)
            if cfg.gyro_sigma_radps > 0
            else 0.0
        )
        out = clean_imu.astype(np.float64, copy=True)
        out[:3] = out[:3] + self._accel_bias + accel_noise
        out[3:] = out[3:] + self._gyro_bias + gyro_noise
        return out


class WheelEncoderNoiseModel:
    """Optional offline wheel encoder perturbation with scale bias and jitter."""

    def __init__(self, config: WheelEncoderConfig, num_wheels: int) -> None:
        self.config = config
        self._num_wheels = num_wheels
        self._rng: np.random.Generator | None = None
        self._slip_factors = np.ones(num_wheels, dtype=np.float64)

    def reset(self, seed: int) -> None:
        self._rng = np.random.Generator(np.random.PCG64(seed))
        cfg = self.config.noise
        if cfg.enabled and cfg.slip_scale_max > 0:
            # Per-wheel systematic slip bias sampled once per episode in [min, max].
            # Positive slip means wheels spin faster than ground progress, so encoder
            # readings over-report effective ground speed by +(2%..5%).
            magnitudes = self._rng.uniform(
                cfg.slip_scale_min, cfg.slip_scale_max, size=self._num_wheels
            )
            self._slip_factors = 1.0 + magnitudes
        else:
            self._slip_factors = np.ones(self._num_wheels, dtype=np.float64)

    @property
    def slip_factors(self) -> tuple[float, ...]:
        return tuple(float(v) for v in self._slip_factors)

    def apply(self, clean_wheels_radps: np.ndarray) -> np.ndarray:
        if clean_wheels_radps.shape != (self._num_wheels,):
            raise ValueError(f"expected wheel vector of shape ({self._num_wheels},)")
        cfg = self.config.noise
        if not cfg.enabled:
            return clean_wheels_radps.astype(np.float64, copy=True)
        rng = self._rng
        if rng is None:
            raise RuntimeError("reset wheel encoder noise before applying augmentation")
        jitter = (
            rng.normal(0.0, cfg.slip_jitter_sigma, size=self._num_wheels)
            if cfg.slip_jitter_sigma > 0
            else 0.0
        )
        white = (
            rng.normal(0.0, cfg.angular_velocity_sigma_radps, size=self._num_wheels)
            if cfg.angular_velocity_sigma_radps > 0
            else 0.0
        )
        return clean_wheels_radps * (self._slip_factors + jitter) + white


class OdometryEstimator:
    """Dead-reckoning Mecanum wheel+IMU odometry with analytical EKF covariance.

    Origin of the `odom` frame is defined as [0, 0, 0] at reset. No ground-truth
    pose ever enters this estimator.
    """

    def __init__(
        self,
        drive: DriveProfile,
        odom_cfg: OdometryConfig,
        enc_cfg: WheelEncoderConfig,
        imu_cfg: ImuConfig | None = None,
    ) -> None:
        self._drive = drive
        self._odom_cfg = odom_cfg
        self._enc_cfg = enc_cfg
        self._imu_cfg = imu_cfg
        self._pose = np.zeros(3, dtype=np.float64)  # [x, y, yaw] in odom frame
        self._twist = np.zeros(3, dtype=np.float64)  # [vx, vy, omega] in robot_base
        self._pose_cov = np.zeros((3, 3), dtype=np.float64)
        self._twist_cov = np.zeros((3, 3), dtype=np.float64)

    def reset(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        self._pose = np.zeros(3, dtype=np.float64)
        self._twist = np.zeros(3, dtype=np.float64)
        self._pose_cov = np.zeros((3, 3), dtype=np.float64)
        self._twist_cov = self._compute_twist_covariance(
            np.zeros(len(self._drive.wheels), dtype=np.float64), use_gyro=False
        )
        return (
            self._pose.copy(),
            self._twist.copy(),
            self._pose_cov.copy(),
            self._twist_cov.copy(),
        )

    def _compute_twist_covariance(
        self, wheel_speeds: np.ndarray, *, use_gyro: bool
    ) -> np.ndarray:
        """Propagate wheel encoder + slip + optional IMU gyro uncertainty into twist_cov."""
        enc_noise = self._enc_cfg.noise
        r = self._drive.wheel_radius_m
        n = len(self._drive.wheels)
        slip_rel = (
            0.5 * (enc_noise.slip_scale_min + enc_noise.slip_scale_max)
            if enc_noise.enabled
            else 0.0
        )
        sigma_w = enc_noise.angular_velocity_sigma_radps if enc_noise.enabled else 0.0
        # Per-wheel variance combines white noise and speed-proportional slip uncertainty.
        var_wheels = sigma_w**2 + (slip_rel * wheel_speeds) ** 2 + (
            (enc_noise.slip_jitter_sigma * wheel_speeds) ** 2
            if enc_noise.enabled
            else 0.0
        )
        if n == 4:
            half_sum = (self._drive.wheelbase_m + self._drive.wheel_separation_m) / 2.0
            k_lin = (0.25 * r) ** 2
            k_ang = (0.25 * r / half_sum) ** 2
            sum_var = float(np.sum(var_wheels))
            var_vx = max(k_lin * sum_var, self._odom_cfg.min_linear_process_sigma_mps**2)
            # Lateral Mecanum roller motion experiences higher slip sensitivity than longitudinal.
            var_vy = max(
                1.5 * k_lin * sum_var, self._odom_cfg.min_linear_process_sigma_mps**2
            )
            var_wz_wheel = max(
                k_ang * sum_var, self._odom_cfg.min_angular_process_sigma_radps**2
            )
        else:
            k_lin = (0.5 * r) ** 2
            k_ang = (r / self._drive.wheel_separation_m) ** 2
            sum_var = float(np.sum(var_wheels))
            var_vx = max(k_lin * sum_var, self._odom_cfg.min_linear_process_sigma_mps**2)
            var_vy = 1e-12
            var_wz_wheel = max(
                k_ang * sum_var, self._odom_cfg.min_angular_process_sigma_radps**2
            )

        if use_gyro and self._imu_cfg is not None:
            imu_n = self._imu_cfg.noise
            sigma_g = (
                sqrt(imu_n.gyro_sigma_radps**2 + imu_n.gyro_bias_init_sigma_radps**2)
                if imu_n.enabled
                else self._odom_cfg.min_angular_process_sigma_radps
            )
            var_gyro = max(
                sigma_g**2, self._odom_cfg.min_angular_process_sigma_radps**2
            )
            var_wz = 1.0 / (1.0 / var_wz_wheel + 1.0 / var_gyro)
        else:
            var_wz = var_wz_wheel
        return np.diag([var_vx, var_vy, var_wz])

    def update(
        self,
        measured_wheels_radps: np.ndarray,
        dt_s: float,
        *,
        measured_gyro_z_radps: float | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Integrate wheel kinematics + optional IMU gyro Z and propagate 3x3 EKF covariance."""
        wheel_twist = self._drive.forward_kinematics(
            tuple(float(w) for w in measured_wheels_radps)
        )
        use_gyro = (
            self._odom_cfg.fuse_imu_gyro
            and self._imu_cfg is not None
            and measured_gyro_z_radps is not None
        )
        twist_cov_wheel = self._compute_twist_covariance(
            measured_wheels_radps, use_gyro=False
        )
        var_wz_wheel = float(twist_cov_wheel[2, 2])
        if use_gyro and self._imu_cfg is not None:
            imu_n = self._imu_cfg.noise
            sigma_g = (
                sqrt(imu_n.gyro_sigma_radps**2 + imu_n.gyro_bias_init_sigma_radps**2)
                if imu_n.enabled
                else self._odom_cfg.min_angular_process_sigma_radps
            )
            var_gyro = max(
                sigma_g**2, self._odom_cfg.min_angular_process_sigma_radps**2
            )
            inv_sum = 1.0 / var_wz_wheel + 1.0 / var_gyro
            omega_est = (
                wheel_twist.angular_z / var_wz_wheel
                + float(measured_gyro_z_radps) / var_gyro
            ) / inv_sum
            var_wz = 1.0 / inv_sum
        else:
            omega_est = wheel_twist.angular_z
            var_wz = var_wz_wheel

        vx, vy = wheel_twist.linear_x, wheel_twist.linear_y
        twist_cov = np.diag([twist_cov_wheel[0, 0], twist_cov_wheel[1, 1], var_wz])

        if dt_s > 0:
            theta = float(self._pose[2])
            theta_mid = wrap_yaw(theta + 0.5 * omega_est * dt_s)
            c, s = cos(theta_mid), sin(theta_mid)
            dx_b = vx * dt_s
            dy_b = vy * dt_s
            dtheta = omega_est * dt_s

            self._pose[0] += c * dx_b - s * dy_b
            self._pose[1] += s * dx_b + c * dy_b
            self._pose[2] = wrap_yaw(theta + dtheta)

            # Analytical EKF state-transition and input Jacobians
            f_mat = np.array(
                [
                    [1.0, 0.0, -s * dx_b - c * dy_b],
                    [0.0, 1.0, c * dx_b - s * dy_b],
                    [0.0, 0.0, 1.0],
                ],
                dtype=np.float64,
            )
            g_mat = np.array(
                [
                    [c * dt_s, -s * dt_s, 0.5 * (-s * dx_b - c * dy_b) * dt_s],
                    [s * dt_s, c * dt_s, 0.5 * (c * dx_b - s * dy_b) * dt_s],
                    [0.0, 0.0, dt_s],
                ],
                dtype=np.float64,
            )
            p_next = f_mat @ self._pose_cov @ f_mat.T + g_mat @ twist_cov @ g_mat.T
            self._pose_cov = 0.5 * (p_next + p_next.T)

        self._twist = np.array([vx, vy, omega_est], dtype=np.float64)
        self._twist_cov = twist_cov
        return (
            self._pose.copy(),
            self._twist.copy(),
            self._pose_cov.copy(),
            self._twist_cov.copy(),
        )
