"""Sensor calibration, frame transforms, and observable mission context.

Strictly engine-independent and observation-only: never imports MuJoCo and
never consumes ``GroundTruthState`` or clean sensor references.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin
from typing import Any

import numpy as np

from narrow_nav.core.errors import ConfigurationError, ContractError
from narrow_nav.core.geometry import wrap_yaw
from narrow_nav.core.observations import SensorObservation
from narrow_nav.core.types import ROBOT_BASE_FRAME, Pose2D
from narrow_nav.core.validation import finite, identifier, integer, positive
from narrow_nav.simulation.depth_config import (
    DEFAULT_DEPTH_UPWARD_PITCH_DEG,
    DEPTH_FRAME_ID,
    DEPTH_OPTICAL_OFFSET_XY_M,
    DEPTH_SENSOR_ID,
    DepthCalibration,
    DepthCameraConfig,
    PinholeCalibration,
    depth_optical_rotation,
)
from narrow_nav.simulation.lidar_config import (
    LIDAR_FRAME_ID,
    LIDAR_SENSOR_ID,
    LidarConfig,
)
from narrow_nav.simulation.proprioception_config import (
    IMU_FRAME_ID,
    IMU_SENSOR_ID,
    ODOMETRY_FRAME_ID,
    ODOMETRY_SENSOR_ID,
    WHEEL_ENCODER_SENSOR_ID,
    ImuConfig,
    OdometryConfig,
    WheelEncoderConfig,
    parse_odometry_payload,
)

# Default Mecanum robot mount coordinates relative to robot_base (base_footprint on floor z = 0).
DEFAULT_DEPTH_OPTICAL_TRANSLATION_M: tuple[float, float, float] = (
    *DEPTH_OPTICAL_OFFSET_XY_M,
    0.50,
)
DEFAULT_BASE_SCAN_TRANSLATION_M: tuple[float, float, float] = (0.070, 0.0, 0.20)
DEFAULT_IMU_LINK_TRANSLATION_M: tuple[float, float, float] = (0.0, 0.0, 0.10)

# Rotation mapping vectors from ROS/RealSense depth_optical (+X right, +Y down, +Z forward)
# into robot_base (+X forward, +Y left, +Z up) at the default +5 deg upward mount pitch.
DEPTH_OPTICAL_TO_ROBOT_BASE_ROTATION = depth_optical_rotation(
    DEFAULT_DEPTH_UPWARD_PITCH_DEG
)

IDENTITY_ROTATION_3X3: tuple[tuple[float, float, float], ...] = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)


@dataclass(frozen=True, slots=True)
class ExtrinsicSE3:
    """Rigid SE(3) transform mapping points from ``child_frame`` into ``parent_frame``."""

    parent_frame: str
    child_frame: str
    translation_m: tuple[float, float, float]
    rotation_matrix: tuple[tuple[float, float, float], ...] = IDENTITY_ROTATION_3X3

    def __post_init__(self) -> None:
        identifier(self.parent_frame, "parent_frame")
        identifier(self.child_frame, "child_frame")
        if len(self.translation_m) != 3:
            raise ConfigurationError("translation_m must have length 3")
        for idx, val in enumerate(self.translation_m):
            finite(val, f"translation_m[{idx}]")
        if len(self.rotation_matrix) != 3 or any(
            len(row) != 3 for row in self.rotation_matrix
        ):
            raise ConfigurationError("rotation_matrix must be 3x3")
        rot = np.asarray(self.rotation_matrix, dtype=np.float64)
        if not np.all(np.isfinite(rot)):
            raise ConfigurationError("rotation_matrix entries must be finite")
        orth_err = float(np.max(np.abs(rot.T @ rot - np.eye(3))))
        det = float(np.linalg.det(rot))
        if orth_err > 1e-6 or abs(det - 1.0) > 1e-6:
            raise ConfigurationError(
                f"rotation_matrix must be a proper SO(3) matrix (orth_err={orth_err:.2e}, det={det:.6f})"
            )

    def as_arrays(self) -> tuple[np.ndarray, np.ndarray]:
        """Return ``(R_parent_child, t_parent_child)`` as float64 NumPy arrays."""
        return (
            np.asarray(self.rotation_matrix, dtype=np.float64),
            np.asarray(self.translation_m, dtype=np.float64),
        )

    def child_to_parent(self, points_child: np.ndarray) -> np.ndarray:
        """Transform point(s) of shape ``(3,)`` or ``(N, 3)`` from child to parent frame."""
        pts = np.asarray(points_child, dtype=np.float64)
        single = pts.ndim == 1
        if single:
            pts = pts[None, :]
        if pts.ndim != 2 or pts.shape[1] != 3:
            raise ValueError("points_child must have shape (3,) or (N, 3)")
        rot, trans = self.as_arrays()
        out = pts @ rot.T + trans[None, :]
        return out[0] if single else out

    def parent_to_child(self, points_parent: np.ndarray) -> np.ndarray:
        """Transform point(s) of shape ``(3,)`` or ``(N, 3)`` from parent to child frame."""
        pts = np.asarray(points_parent, dtype=np.float64)
        single = pts.ndim == 1
        if single:
            pts = pts[None, :]
        if pts.ndim != 2 or pts.shape[1] != 3:
            raise ValueError("points_parent must have shape (3,) or (N, 3)")
        rot, trans = self.as_arrays()
        out = (pts - trans[None, :]) @ rot
        return out[0] if single else out

    def rotate_child_to_parent(self, vectors_child: np.ndarray) -> np.ndarray:
        """Rotate free vector(s) of shape ``(3,)`` or ``(N, 3)`` from child to parent."""
        vecs = np.asarray(vectors_child, dtype=np.float64)
        single = vecs.ndim == 1
        if single:
            vecs = vecs[None, :]
        if vecs.ndim != 2 or vecs.shape[1] != 3:
            raise ValueError("vectors_child must have shape (3,) or (N, 3)")
        rot, _ = self.as_arrays()
        out = vecs @ rot.T
        return out[0] if single else out

    def rotate_parent_to_child(self, vectors_parent: np.ndarray) -> np.ndarray:
        """Rotate free vector(s) of shape ``(3,)`` or ``(N, 3)`` from parent to child."""
        vecs = np.asarray(vectors_parent, dtype=np.float64)
        single = vecs.ndim == 1
        if single:
            vecs = vecs[None, :]
        if vecs.ndim != 2 or vecs.shape[1] != 3:
            raise ValueError("vectors_parent must have shape (3,) or (N, 3)")
        rot, _ = self.as_arrays()
        out = vecs @ rot
        return out[0] if single else out


@dataclass(frozen=True, slots=True)
class SensorCalibrationBundle:
    """Resolved intrinsics, extrinsics, ranges, and latency offsets for onboard sensors."""

    schema_version: int = 1
    robot_base_frame: str = ROBOT_BASE_FRAME
    odom_frame: str = ODOMETRY_FRAME_ID
    depth_calibration: DepthCalibration | None = None
    depth_native_calibration: DepthCalibration | None = None
    depth_min_range_m: float = 0.30
    depth_max_range_m: float = 6.0
    lidar_config: LidarConfig | None = None
    base_to_depth_optical: ExtrinsicSE3 = ExtrinsicSE3(
        ROBOT_BASE_FRAME,
        DEPTH_FRAME_ID,
        DEFAULT_DEPTH_OPTICAL_TRANSLATION_M,
        DEPTH_OPTICAL_TO_ROBOT_BASE_ROTATION,
    )
    base_to_base_scan: ExtrinsicSE3 = ExtrinsicSE3(
        ROBOT_BASE_FRAME,
        LIDAR_FRAME_ID,
        DEFAULT_BASE_SCAN_TRANSLATION_M,
        IDENTITY_ROTATION_3X3,
    )
    base_to_imu_link: ExtrinsicSE3 = ExtrinsicSE3(
        ROBOT_BASE_FRAME,
        IMU_FRAME_ID,
        DEFAULT_IMU_LINK_TRANSLATION_M,
        IDENTITY_ROTATION_3X3,
    )
    time_offsets_ns: tuple[tuple[str, int], ...] = (
        (DEPTH_SENSOR_ID, 40_000_000),
        (LIDAR_SENSOR_ID, 0),
        (IMU_SENSOR_ID, 0),
        (WHEEL_ENCODER_SENSOR_ID, 0),
        (ODOMETRY_SENSOR_ID, 0),
    )

    def __post_init__(self) -> None:
        if integer(self.schema_version, "schema_version") != 1:
            raise ConfigurationError("SensorCalibrationBundle requires schema_version=1")
        identifier(self.robot_base_frame, "robot_base_frame")
        identifier(self.odom_frame, "odom_frame")
        positive(self.depth_min_range_m, "depth_min_range_m")
        positive(self.depth_max_range_m, "depth_max_range_m")
        if self.depth_min_range_m >= self.depth_max_range_m:
            raise ConfigurationError("depth_min_range_m must be below depth_max_range_m")
        for sensor_id, offset in self.time_offsets_ns:
            identifier(sensor_id, "time_offsets_ns.sensor_id")
            integer(offset, f"time_offsets_ns[{sensor_id}]", minimum=0)

    def latency_ns(self, sensor_id: str) -> int:
        """Return configured publication latency offset in nanoseconds for ``sensor_id``."""
        mapping = dict(self.time_offsets_ns)
        if sensor_id not in mapping:
            raise KeyError(f"unknown sensor_id {sensor_id!r} in calibration time_offsets_ns")
        return mapping[sensor_id]

    @property
    def depth_hfov_rad(self) -> float | None:
        """Effective horizontal FOV (rad) of the published depth image."""
        cal = self.depth_calibration
        if cal is None:
            return None
        left = atan2(cal.cx_px + 0.5, cal.fx_px)
        right = atan2(cal.width - cal.cx_px - 0.5, cal.fx_px)
        return float(left + right)

    @property
    def depth_vfov_rad(self) -> float | None:
        """Effective vertical FOV (rad) of the published depth image."""
        cal = self.depth_calibration
        if cal is None:
            return None
        top = atan2(cal.cy_px + 0.5, cal.fy_px)
        bottom = atan2(cal.height - cal.cy_px - 0.5, cal.fy_px)
        return float(top + bottom)

    def summary_dict(self) -> dict[str, Any]:
        """Serialize calibration metadata for manifests and QA evidence."""
        cal = self.depth_calibration
        return {
            "schema_version": self.schema_version,
            "robot_base_frame": self.robot_base_frame,
            "odom_frame": self.odom_frame,
            "time_offsets_ns": dict(self.time_offsets_ns),
            "depth": (
                {
                    "width": cal.width,
                    "height": cal.height,
                    "fx_px": cal.fx_px,
                    "fy_px": cal.fy_px,
                    "cx_px": cal.cx_px,
                    "cy_px": cal.cy_px,
                    "min_range_m": self.depth_min_range_m,
                    "max_range_m": self.depth_max_range_m,
                    "hfov_rad": self.depth_hfov_rad,
                    "vfov_rad": self.depth_vfov_rad,
                    "translation_in_base_m": list(self.base_to_depth_optical.translation_m),
                    "rotation_optical_to_base": [
                        list(row)
                        for row in self.base_to_depth_optical.rotation_matrix
                    ],
                }
                if cal is not None
                else None
            ),
            "lidar": (
                {
                    "num_rays": self.lidar_config.num_rays,
                    "angle_min_rad": self.lidar_config.angle_min_rad,
                    "angle_increment_rad": self.lidar_config.angle_increment_rad,
                    "min_range_m": self.lidar_config.min_range_m,
                    "max_range_m": self.lidar_config.max_range_m,
                    "translation_in_base_m": list(self.base_to_base_scan.translation_m),
                }
                if self.lidar_config is not None
                else None
            ),
            "imu": {
                "frame_id": self.base_to_imu_link.child_frame,
                "translation_in_base_m": list(self.base_to_imu_link.translation_m),
            },
        }


def build_mecanum_calibration(
    *,
    depth_config: DepthCameraConfig | None = None,
    lidar_config: LidarConfig | None = None,
    imu_config: ImuConfig | None = None,
    wheel_encoder_config: WheelEncoderConfig | None = None,
    odometry_config: OdometryConfig | None = None,
    lidar_height_m: float = 0.20,
    depth_camera_height_m: float = 0.50,
    imu_height_m: float = 0.10,
) -> SensorCalibrationBundle:
    """Build exact calibration bundle matching the Mecanum MJCF sensor mounts."""
    offsets: list[tuple[str, int]] = []
    if depth_config is not None:
        offsets.append((DEPTH_SENSOR_ID, depth_config.latency_ns))
    if lidar_config is not None:
        offsets.append((LIDAR_SENSOR_ID, lidar_config.latency_ns))
    if imu_config is not None:
        offsets.append((IMU_SENSOR_ID, imu_config.latency_ns))
    if wheel_encoder_config is not None:
        offsets.append((WHEEL_ENCODER_SENSOR_ID, wheel_encoder_config.latency_ns))
    if odometry_config is not None:
        offsets.append((ODOMETRY_SENSOR_ID, odometry_config.latency_ns))
    if not offsets:
        offsets = [
            (DEPTH_SENSOR_ID, 0),
            (LIDAR_SENSOR_ID, 0),
            (IMU_SENSOR_ID, 0),
            (WHEEL_ENCODER_SENSOR_ID, 0),
            (ODOMETRY_SENSOR_ID, 0),
        ]

    return SensorCalibrationBundle(
        depth_calibration=(
            depth_config.effective_calibration if depth_config is not None else None
        ),
        depth_native_calibration=(
            depth_config.calibration if depth_config is not None else None
        ),
        depth_min_range_m=(
            depth_config.noise.min_depth_m if depth_config is not None else 0.30
        ),
        depth_max_range_m=(
            depth_config.noise.max_depth_m if depth_config is not None else 6.0
        ),
        lidar_config=lidar_config,
        base_to_depth_optical=ExtrinsicSE3(
            ROBOT_BASE_FRAME,
            DEPTH_FRAME_ID,
            (*DEPTH_OPTICAL_OFFSET_XY_M, float(depth_camera_height_m)),
            depth_optical_rotation(depth_config.upward_pitch_deg)
            if depth_config is not None
            else DEPTH_OPTICAL_TO_ROBOT_BASE_ROTATION,
        ),
        base_to_base_scan=ExtrinsicSE3(
            ROBOT_BASE_FRAME,
            LIDAR_FRAME_ID,
            (
                DEFAULT_BASE_SCAN_TRANSLATION_M[0],
                DEFAULT_BASE_SCAN_TRANSLATION_M[1],
                float(lidar_height_m),
            ),
            IDENTITY_ROTATION_3X3,
        ),
        base_to_imu_link=ExtrinsicSE3(
            ROBOT_BASE_FRAME,
            IMU_FRAME_ID,
            (0.0, 0.0, float(imu_height_m)),
            IDENTITY_ROTATION_3X3,
        ),
        time_offsets_ns=tuple(offsets),
    )


def depth_pixel_to_optical(
    u: np.ndarray | float,
    v: np.ndarray | float,
    depth_m: np.ndarray | float,
    calibration: DepthCalibration,
) -> np.ndarray:
    """Unproject pixel ``(u, v)`` and optical depth ``z`` (m) into ``depth_optical`` XYZ."""
    u_arr = np.asarray(u, dtype=np.float64)
    v_arr = np.asarray(v, dtype=np.float64)
    z_arr = np.asarray(depth_m, dtype=np.float64)
    x_opt = (u_arr - calibration.cx_px) * z_arr / calibration.fx_px
    y_opt = (v_arr - calibration.cy_px) * z_arr / calibration.fy_px
    return np.stack((x_opt, y_opt, z_arr), axis=-1)


def optical_to_depth_pixel(
    points_optical: np.ndarray,
    calibration: PinholeCalibration,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project ``depth_optical`` XYZ point(s) into ``(u, v, z_opt)`` pixel coordinates."""
    pts = np.asarray(points_optical, dtype=np.float64)
    single = pts.ndim == 1
    if single:
        pts = pts[None, :]
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError("points_optical must have shape (3,) or (N, 3)")
    z = pts[:, 2]
    safe_z = np.where(z > 1e-9, z, np.nan)
    u = calibration.fx_px * (pts[:, 0] / safe_z) + calibration.cx_px
    v = calibration.fy_px * (pts[:, 1] / safe_z) + calibration.cy_px
    if single:
        return np.asarray(u[0]), np.asarray(v[0]), np.asarray(z[0])
    return u, v, z


def depth_pixel_to_robot_base(
    u: np.ndarray | float,
    v: np.ndarray | float,
    depth_m: np.ndarray | float,
    bundle: SensorCalibrationBundle,
) -> np.ndarray:
    """Unproject pixel ``(u, v, depth_m)`` directly into ``robot_base`` 3D coordinates."""
    if bundle.depth_calibration is None:
        raise ConfigurationError("depth_calibration is not configured in bundle")
    pts_opt = depth_pixel_to_optical(u, v, depth_m, bundle.depth_calibration)
    orig_shape = pts_opt.shape
    flat = pts_opt.reshape(-1, 3)
    out = bundle.base_to_depth_optical.child_to_parent(flat)
    return out.reshape(orig_shape)


def robot_base_to_depth_pixel(
    points_base: np.ndarray,
    bundle: SensorCalibrationBundle,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project 3D point(s) in ``robot_base`` into depth image ``(u, v, z_opt)``."""
    if bundle.depth_calibration is None:
        raise ConfigurationError("depth_calibration is not configured in bundle")
    pts_opt = bundle.base_to_depth_optical.parent_to_child(points_base)
    return optical_to_depth_pixel(pts_opt, bundle.depth_calibration)


def lidar_scan_to_base_scan_xy(
    ranges_m: np.ndarray,
    valid_mask: np.ndarray | None,
    lidar_config: LidarConfig,
) -> tuple[np.ndarray, np.ndarray]:
    """Convert 2D LiDAR polar ranges into Cartesian XY points in ``base_scan`` frame."""
    ranges = np.asarray(ranges_m, dtype=np.float64)
    if ranges.shape != (lidar_config.num_rays,):
        raise ValueError(
            f"expected {lidar_config.num_rays} LiDAR ranges, got {ranges.shape}"
        )
    if valid_mask is None:
        mask = (
            np.isfinite(ranges)
            & (ranges >= lidar_config.min_range_m)
            & (ranges <= lidar_config.max_range_m)
        )
    else:
        mask = np.asarray(valid_mask, dtype=bool)
        if mask.shape != ranges.shape:
            raise ValueError("lidar valid_mask must match ranges shape")
    angles = lidar_config.angle_min_rad + (
        np.arange(lidar_config.num_rays, dtype=np.float64)
        * lidar_config.angle_increment_rad
    )
    xs = ranges * np.cos(angles)
    ys = ranges * np.sin(angles)
    return np.column_stack((xs, ys)), mask


def lidar_scan_to_robot_base_xy(
    ranges_m: np.ndarray,
    valid_mask: np.ndarray | None,
    bundle: SensorCalibrationBundle,
) -> tuple[np.ndarray, np.ndarray]:
    """Convert 2D LiDAR scan into Cartesian XY points in ``robot_base`` frame."""
    if bundle.lidar_config is None:
        raise ConfigurationError("lidar_config is not configured in bundle")
    pts_scan_xy, mask = lidar_scan_to_base_scan_xy(
        ranges_m, valid_mask, bundle.lidar_config
    )
    pts_scan_3d = np.column_stack((pts_scan_xy, np.zeros(len(pts_scan_xy), dtype=np.float64)))
    pts_base_3d = bundle.base_to_base_scan.child_to_parent(pts_scan_3d)
    return pts_base_3d[:, :2], mask


def robot_base_to_odom_xy(
    points_base_xy: np.ndarray,
    odom_pose: tuple[float, float, float] | np.ndarray,
) -> np.ndarray:
    """Transform 2D point(s) from ``robot_base`` into ``odom`` using ``(x, y, yaw)``."""
    pts = np.asarray(points_base_xy, dtype=np.float64)
    single = pts.ndim == 1
    if single:
        pts = pts[None, :]
    if pts.ndim != 2 or pts.shape[1] != 2:
        raise ValueError("points_base_xy must have shape (2,) or (N, 2)")
    ox, oy, oyaw = float(odom_pose[0]), float(odom_pose[1]), float(odom_pose[2])
    c, s = cos(oyaw), sin(oyaw)
    wx = ox + c * pts[:, 0] - s * pts[:, 1]
    wy = oy + s * pts[:, 0] + c * pts[:, 1]
    out = np.column_stack((wx, wy))
    return out[0] if single else out


def odom_to_robot_base_xy(
    points_odom_xy: np.ndarray,
    odom_pose: tuple[float, float, float] | np.ndarray,
) -> np.ndarray:
    """Transform 2D point(s) from ``odom`` into ``robot_base`` using ``(x, y, yaw)``."""
    pts = np.asarray(points_odom_xy, dtype=np.float64)
    single = pts.ndim == 1
    if single:
        pts = pts[None, :]
    if pts.ndim != 2 or pts.shape[1] != 2:
        raise ValueError("points_odom_xy must have shape (2,) or (N, 2)")
    ox, oy, oyaw = float(odom_pose[0]), float(odom_pose[1]), float(odom_pose[2])
    dx = pts[:, 0] - ox
    dy = pts[:, 1] - oy
    c, s = cos(oyaw), sin(oyaw)
    bx = c * dx + s * dy
    by = -s * dx + c * dy
    out = np.column_stack((bx, by))
    return out[0] if single else out


def world_goal_to_odom_goal(
    mission_initial_pose_world: Pose2D | tuple[float, float, float],
    mission_goal_world_xy: tuple[float, float],
) -> tuple[float, float]:
    """Express the mission goal in the episode ``odom`` frame initialized at robot reset.

    Called once at mission initialization so downstream policy navigation computes
    ``pointgoal_gps_compass`` strictly from ``goal_odom`` + onboard ``obs_odometry``
    without ever touching live ``GroundTruthState``.
    """
    if isinstance(mission_initial_pose_world, Pose2D):
        x0, y0, yaw0 = (
            mission_initial_pose_world.x,
            mission_initial_pose_world.y,
            mission_initial_pose_world.yaw,
        )
    else:
        x0, y0, yaw0 = (
            float(mission_initial_pose_world[0]),
            float(mission_initial_pose_world[1]),
            float(mission_initial_pose_world[2]),
        )
    gx, gy = float(mission_goal_world_xy[0]), float(mission_goal_world_xy[1])
    dx = gx - x0
    dy = gy - y0
    c, s = cos(yaw0), sin(yaw0)
    return (c * dx + s * dy, -s * dx + c * dy)


def compute_pointgoal_and_heading(
    odometry_sample: SensorObservation,
    goal_odom_xy: tuple[float, float],
) -> dict[str, Any]:
    """Compute observable ``pointgoal_gps_compass [rho, phi]`` and ``heading`` strictly from odometry.

    Parameters
    ----------
    odometry_sample:
        Valid onboard ``SensorObservation`` with ``sensor_id == 'odometry'``.
    goal_odom_xy:
        Mission target coordinates expressed in the episode's initial ``odom`` frame.

    Returns
    -------
    dict
        ``pointgoal_gps_compass`` as ``(rho_m, phi_rad)`` in ``robot_base`` (``rho >= 0``,
        ``phi in [-pi, pi)``) and ``heading_rad`` relative to initial episode orientation.
    """
    if not isinstance(odometry_sample, SensorObservation):
        raise ContractError("odometry_sample must be a SensorObservation")
    if odometry_sample.sensor_id != ODOMETRY_SENSOR_ID:
        raise ContractError("compute_pointgoal_and_heading requires sensor_id='odometry'")
    if odometry_sample.status != "valid" or odometry_sample.payload is None:
        raise ContractError("compute_pointgoal_and_heading requires a valid odometry payload")
    parsed = parse_odometry_payload(odometry_sample.payload)
    pose_est = parsed["pose_est_odom"]
    goal_base = odom_to_robot_base_xy(np.asarray(goal_odom_xy, dtype=np.float64), pose_est)
    rho = float(hypot(float(goal_base[0]), float(goal_base[1])))
    phi = float(wrap_yaw(atan2(float(goal_base[1]), float(goal_base[0]))))
    heading = float(wrap_yaw(float(pose_est[2])))
    # Normalize boundary -pi/pi into [-pi, pi)
    if phi >= pi:
        phi -= 2.0 * pi
    if heading >= pi:
        heading -= 2.0 * pi
    return {
        "pointgoal_gps_compass": (rho, phi),
        "heading_rad": heading,
        "goal_in_robot_base_xy_m": (float(goal_base[0]), float(goal_base[1])),
        "odom_pose_est": (float(pose_est[0]), float(pose_est[1]), heading),
        "odom_twist_est_base": tuple(float(v) for v in parsed["twist_est_base"]),
        "pointgoal_frame_id": ROBOT_BASE_FRAME,
        "heading_frame_id": ODOMETRY_FRAME_ID,
        "odometry_capture_time_ns": odometry_sample.capture_time_ns,
        "odometry_available_time_ns": odometry_sample.available_time_ns,
        "channel": "observation_only",
    }
