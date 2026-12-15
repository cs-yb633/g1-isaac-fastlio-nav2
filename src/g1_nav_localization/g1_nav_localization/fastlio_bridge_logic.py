"""Pure SE(3) math bridging FAST-LIO2 (camera_init -> body) to planar G1 base_footprint."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class PlanarPose:
    x: float
    y: float
    z: float
    yaw: float
    qx: float
    qy: float
    qz: float
    qw: float


@dataclass(frozen=True)
class PlanarTwist:
    vx: float
    vy: float
    wz: float


def _quat_mul(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _quat_conj(q):
    return (-q[0], -q[1], -q[2], q[3])


def _quat_rotate(q, v):
    qv = _quat_mul(_quat_mul(q, (v[0], v[1], v[2], 0.0)), _quat_conj(q))
    return (qv[0], qv[1], qv[2])


def rpy_to_quat(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quat_to_yaw(q) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def invert_transform(t, q):
    qi = _quat_conj(q)
    rt = _quat_rotate(qi, t)
    return (-rt[0], -rt[1], -rt[2]), qi


def compose_transform(t1, q1, t2, q2):
    rt2 = _quat_rotate(q1, t2)
    t = (t1[0] + rt2[0], t1[1] + rt2[1], t1[2] + rt2[2])
    q = _quat_mul(q1, q2)
    norm = math.sqrt(sum(c * c for c in q))
    if norm > 1e-12:
        q = tuple(c / norm for c in q)
    return t, q


class FastLioOdomBridge:
    """Convert FAST-LIO2 6-DoF LiDAR/IMU odometry into G1 planar TF & body twist.

    Given:
      - T_world_imu from FAST-LIO2 (/Odometry)
      - T_base_lidar (robot_center/base -> livox_frame extrinsic)
    Computes:
      - T_world_base = T_world_imu * T_imu_lidar * inv(T_base_lidar)
      - Anchors initial world origin to (0, 0, yaw=0) so odom starts cleanly at origin.
      - Decomposes into planar (odom -> base_footprint) and residual (base_footprint -> robot_center).
    """

    def __init__(
        self,
        *,
        base_to_lidar_xyz=(0.0, 0.0, 0.472434),
        base_to_lidar_rpy=(math.pi, 0.05112069379091391, 0.0),
        imu_to_lidar_xyz=(0., 0., 0.),
        imu_to_lidar_rotation=(1., 0., 0., 0., 1., 0., 0., 0., 1.),
        nominal_base_height_m: float = 0.726,
        anchor_origin: bool = True,
        max_abs_position_m: float = 1000.0,
    ) -> None:
        self._t_bl = tuple(float(v) for v in base_to_lidar_xyz)
        self._q_bl = rpy_to_quat(*base_to_lidar_rpy)
        self._t_lb, self._q_lb = invert_transform(self._t_bl, self._q_bl)
        R = np.asarray(imu_to_lidar_rotation, dtype=float).reshape(3, 3)
        t = np.asarray(imu_to_lidar_xyz, dtype=float)
        if (t.shape != (3,) or not np.isfinite(t).all() or not np.isfinite(R).all()
                or not np.allclose(R.T @ R, np.eye(3), atol=1e-5) or np.linalg.det(R) <= 0):
            raise ValueError("Invalid rigid transform T_imu_lidar")
        self._t_ib, self._q_ib = compose_transform(
            t, Rotation.from_matrix(R).as_quat(), self._t_lb, self._q_lb
        )
        self._nominal_z = float(nominal_base_height_m)
        self._anchor_origin = bool(anchor_origin)
        self._max_abs_pos = float(max_abs_position_m)

        self._origin_inv: Optional[Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]] = None
        self._prev_pose: Optional[Tuple[float, float, float, float]] = None  # (stamp, x, y, yaw)
        self._last_twist = PlanarTwist(0.0, 0.0, 0.0)

    def update(self, stamp_sec: float, imu_xyz, imu_quat):
        """Return (odom_to_base_tf, base_to_center_tf, planar_twist) or None if invalid."""
        if not math.isfinite(stamp_sec) or stamp_sec <= 0.0:
            return None
        if any(not math.isfinite(v) or abs(v) > self._max_abs_pos for v in imu_xyz):
            return None
        qnorm = math.sqrt(sum(c * c for c in imu_quat))
        if not math.isfinite(qnorm) or qnorm < 1e-6 or abs(qnorm - 1.0) > 1e-2:
            return None
        if self._prev_pose and stamp_sec <= self._prev_pose[0]:
            return None
        ql = tuple(c / qnorm for c in imu_quat)

        # T_world_center = T_world_imu * T_imu_lidar * inv(T_center_lidar)
        t_wc, q_wc = compose_transform(imu_xyz, ql, self._t_ib, self._q_ib)

        if self._anchor_origin:
            if self._origin_inv is None:
                # Anchor initial planar (x, y, yaw) to origin while preserving height
                init_yaw = quat_to_yaw(q_wc)
                q_init_planar = rpy_to_quat(0.0, 0.0, init_yaw)
                self._origin_inv = invert_transform((t_wc[0], t_wc[1], t_wc[2] - self._nominal_z), q_init_planar)
            t_wc, q_wc = compose_transform(self._origin_inv[0], self._origin_inv[1], t_wc, q_wc)

        yaw = quat_to_yaw(q_wc)
        q_planar = rpy_to_quat(0.0, 0.0, yaw)
        _, q_planar_inv = invert_transform((0.0, 0.0, 0.0), q_planar)
        q_res = _quat_mul(q_planar_inv, q_wc)
        rnorm = math.sqrt(sum(c * c for c in q_res))
        q_res = tuple(c / rnorm for c in q_res)

        # Estimate smooth body-frame planar twist from successive poses
        twist = self._last_twist
        if self._prev_pose is not None:
            prev_t, prev_x, prev_y, prev_yaw = self._prev_pose
            dt = stamp_sec - prev_t
            if 1e-3 < dt <= 2.0:
                dx = t_wc[0] - prev_x
                dy = t_wc[1] - prev_y
                dyaw = math.atan2(math.sin(yaw - prev_yaw), math.cos(yaw - prev_yaw))
                cos_y, sin_y = math.cos(yaw), math.sin(yaw)
                vx_body = (dx * cos_y + dy * sin_y) / dt
                vy_body = (-dx * sin_y + dy * cos_y) / dt
                wz = dyaw / dt
                # Mild low-pass filter to smooth 10 Hz LiDAR odometry differentiation
                alpha = 0.45
                twist = PlanarTwist(
                    vx=alpha * vx_body + (1.0 - alpha) * self._last_twist.vx,
                    vy=alpha * vy_body + (1.0 - alpha) * self._last_twist.vy,
                    wz=alpha * wz + (1.0 - alpha) * self._last_twist.wz,
                )
        self._prev_pose = (stamp_sec, t_wc[0], t_wc[1], yaw)
        self._last_twist = twist

        odom_to_base = ((t_wc[0], t_wc[1], 0.0), q_planar)
        base_to_center = ((0.0, 0.0, t_wc[2]), q_res)
        return odom_to_base, base_to_center, twist
