"""Hardened 3D ICP scan-to-PCD localization node publishing map->odom TF for Unitree G1."""

import json
import math
from pathlib import Path
from typing import Optional

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
import tf2_ros

from .health import LocalizationHealth
from .fastlio_bridge_logic import quat_to_yaw, rpy_to_quat
from .icp_3d_logic import (
    MapCloudIndex,
    global_yaw_relocalize,
    icp_register_3d,
    matrix_to_se2,
    se2_to_matrix,
)
from .pcd_io import load_pcd_xyz, pack_xyz_pointcloud2, unpack_xyz_pointcloud2, voxel_downsample


class G13DLocalizerNode(Node):
    """Align live 3D obstacle scans against a saved 3D PCD map and publish map->odom TF.

    Safety & robustness guarantees:
      - Refuses localization updates when odom->base_footprint TF is unavailable (never assumes identity).
      - Enforces strict RMSE ceiling, inlier ratio, and continuous-tracking jump limits.
      - Uses Zhang-Singh Hessian degeneracy remapping in long corridors to reduce spurious longitudinal corrections.
      - Performs 360-degree coarse-to-fine relocalization on /initialpose.
    """

    def __init__(self) -> None:
        super().__init__("g1_3d_localizer")
        self.declare_parameter("pcd_path", "/workspace/maps/default/map_3d.pcd")
        self.declare_parameter("scan_cloud_topic", "/g1/obstacle_cloud")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("map_voxel_size", 0.15)
        self.declare_parameter("scan_voxel_size", 0.15)
        self.declare_parameter("max_correspondence_dist", 0.80)
        self.declare_parameter("min_inlier_ratio", 0.35)
        self.declare_parameter("max_rmse_m", 0.15)
        self.declare_parameter("min_eigenvalue", 5.0)
        self.declare_parameter("max_condition_number", 35.0)
        self.declare_parameter("max_correction_trans_m", 0.50)
        self.declare_parameter("max_correction_yaw_rad", 0.45)
        self.declare_parameter("update_rate_hz", 2.0)
        self.declare_parameter("tf_publish_rate_hz", 20.0)
        self.declare_parameter("tf_smoothing_alpha", 0.35)
        self.declare_parameter("initial_x", 0.0)
        self.declare_parameter("initial_y", 0.0)
        self.declare_parameter("initial_yaw", 0.0)

        self._map_frame = str(self.get_parameter("map_frame").value)
        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._scan_voxel = float(self.get_parameter("scan_voxel_size").value)
        self._max_corr = float(self.get_parameter("max_correspondence_dist").value)
        self._min_inlier = float(self.get_parameter("min_inlier_ratio").value)
        self._max_rmse = float(self.get_parameter("max_rmse_m").value)
        self._min_eig = float(self.get_parameter("min_eigenvalue").value)
        self._max_cond = float(self.get_parameter("max_condition_number").value)
        self._max_jump_trans = float(self.get_parameter("max_correction_trans_m").value)
        self._max_jump_yaw = float(self.get_parameter("max_correction_yaw_rad").value)
        self._alpha = float(self.get_parameter("tf_smoothing_alpha").value)

        pcd_path = Path(str(self.get_parameter("pcd_path").value))
        map_voxel = float(self.get_parameter("map_voxel_size").value)
        if not pcd_path.is_file():
            raise FileNotFoundError(f"3D PCD map not found: {pcd_path}")
        raw_map = load_pcd_xyz(pcd_path)
        self._map_pts = voxel_downsample(raw_map, map_voxel)
        self._map_index = MapCloudIndex(self._map_pts)
        self.get_logger().info(
            f"Loaded 3D PCD map {pcd_path}: raw={len(raw_map)} pts, downsampled={len(self._map_pts)} pts"
        )

        self._T_map_odom = se2_to_matrix(
            float(self.get_parameter("initial_x").value),
            float(self.get_parameter("initial_y").value),
            float(self.get_parameter("initial_yaw").value),
        )
        self._pending_relocalize = None
        self._latest_scan_pts = None
        self._scan_stamp = None
        self._health = LocalizationHealth(
            self.declare_parameter("scan_timeout_sec", 0.5).value,
            self.declare_parameter("odom_timeout_sec", 0.35).value,
            self.declare_parameter("tracking_timeout_sec", 1.5).value,
        )
        self._metrics = {}
        self._last_odom = None

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._map_cloud_pub = self.create_publisher(PointCloud2, "/g1/map_cloud", map_qos)
        self._publish_map_cloud()

        self._status_pub = self.create_publisher(String, "/g1/localization_status", 10)
        self._scan_sub = self.create_subscription(
            PointCloud2,
            str(self.get_parameter("scan_cloud_topic").value),
            self._on_scan_cloud,
            qos_profile_sensor_data,
        )
        self._init_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, "/initialpose", self._on_initial_pose, 10
        )

        tf_rate = max(1.0, float(self.get_parameter("tf_publish_rate_hz").value))
        icp_rate = max(0.2, float(self.get_parameter("update_rate_hz").value))
        self._tf_timer = self.create_timer(1.0 / tf_rate, self._publish_tf)
        self._icp_timer = self.create_timer(1.0 / icp_rate, self._run_icp_step)

    def _publish_map_cloud(self) -> None:
        raw, count = pack_xyz_pointcloud2(self._map_pts)
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        msg.height = 1
        msg.width = count
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * count
        msg.is_dense = True
        msg.data = raw
        self._map_cloud_pub.publish(msg)

    def _on_scan_cloud(self, msg: PointCloud2) -> None:
        stamp = Time.from_msg(msg.header.stamp)
        if (msg.header.frame_id != self._base_frame
                or not self._health.fresh_scan(self._now(), stamp.nanoseconds)
                or (self._scan_stamp and stamp.nanoseconds <= self._scan_stamp.nanoseconds)):
            return
        pts = unpack_xyz_pointcloud2(
            bytes(msg.data), msg.fields, msg.point_step, msg.width * msg.height, msg.is_bigendian
        )
        if len(pts) >= 10:
            scan = voxel_downsample(pts, self._scan_voxel)
            if len(scan) >= 15:
                self._latest_scan_pts = scan
                self._scan_stamp = stamp
                self._health.scan = stamp.nanoseconds

    def _on_initial_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quat_to_yaw((q.x, q.y, q.z, q.w))
        self._health.reset()
        self._latest_scan_pts = None
        self._metrics = {}
        self._publish_tf()
        self._pending_relocalize = (float(p.x), float(p.y), float(yaw))
        self.get_logger().info(
            f"Received /initialpose: x={p.x:.3f}, y={p.y:.3f}, yaw={yaw:.3f} rad — triggering 360 deg 3D relocalization"
        )

    def _now(self):
        return self.get_clock().now().nanoseconds

    def _lookup_odom_to_base(self, stamp: Time) -> Optional[np.ndarray]:
        try:
            tf_msg = self._tf_buffer.lookup_transform(self._odom_frame, self._base_frame, stamp)
        except tf2_ros.TransformException:
            return None
        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        pose = se2_to_matrix(t.x, t.y, quat_to_yaw((q.x, q.y, q.z, q.w)))
        return pose if np.isfinite(pose).all() else None

    def _run_icp_step(self) -> None:
        if self._latest_scan_pts is None:
            return
        stamp = self._scan_stamp
        scan, self._latest_scan_pts = self._latest_scan_pts, None
        if not self._health.fresh_scan(self._now(), stamp.nanoseconds):
            return
        T_odom_base = self._lookup_odom_to_base(stamp)
        if T_odom_base is None:
            self._health.failed = "missing_odom_base_tf"
            self._publish_tf()
            return

        previous = self._T_map_odom
        reject_reason = ""
        if self._pending_relocalize is not None:
            ix, iy, iyaw = self._pending_relocalize
            res = global_yaw_relocalize(
                scan,
                self._map_index,
                ix,
                iy,
                iyaw,
                max_correspondence_dist=max(1.2, self._max_corr),
                max_rmse_m=max(0.18, self._max_rmse),
                min_inlier_ratio=self._min_inlier,
            )
            if res.converged:
                self._T_map_odom = res.transform_4x4 @ np.linalg.inv(T_odom_base)
                self.get_logger().info(
                    f"3D Relocalization converged: inlier={res.inlier_ratio:.2f}, "
                    f"rmse={res.rmse_m:.3f}m, cond={res.condition_number:.1f}"
                )
            else:
                reject_reason = res.reject_reason or "relocalization_failed"
                self.get_logger().warning(
                    f"3D Relocalization rejected ({reject_reason}): "
                    f"inlier={res.inlier_ratio:.2f}, rmse={res.rmse_m:.3f}m"
                )
        else:
            T_map_base_pred = self._T_map_odom @ T_odom_base
            res = icp_register_3d(
                scan,
                self._map_index,
                T_map_base_pred,
                max_correspondence_dist=self._max_corr,
                min_inlier_ratio=self._min_inlier,
                max_rmse_m=self._max_rmse,
                min_eigenvalue=self._min_eig,
                max_condition_number=self._max_cond,
                planar_only=True,
                project_degenerate_updates=True,
            )
            if res.converged:
                px, py, pyaw = matrix_to_se2(T_map_base_pred)
                rx, ry, ryaw = matrix_to_se2(res.transform_4x4)
                d_trans = math.hypot(rx - px, ry - py)
                d_yaw = abs(math.atan2(math.sin(ryaw - pyaw), math.cos(ryaw - pyaw)))
                if self._health.success and (d_trans > self._max_jump_trans or d_yaw > self._max_jump_yaw):
                    reject_reason = "correction_jump_exceeded"
                    self.get_logger().warning(
                        f"Rejected ICP jump: d_trans={d_trans:.2f}m, d_yaw={d_yaw:.2f}rad",
                        throttle_duration_sec=2.0,
                    )
                else:
                    T_new_mo = res.transform_4x4 @ np.linalg.inv(T_odom_base)
                    ox, oy, oyaw = matrix_to_se2(self._T_map_odom)
                    nx, ny, nyaw = matrix_to_se2(T_new_mo)
                    dyaw = math.atan2(math.sin(nyaw - oyaw), math.cos(nyaw - oyaw))
                    a = self._alpha if self._health.success else 1.0
                    self._T_map_odom = se2_to_matrix(
                        ox + a * (nx - ox),
                        oy + a * (ny - oy),
                        oyaw + a * dyaw,
                    )
            else:
                reject_reason = res.reject_reason

        if not res.converged:
            reject_reason = reject_reason or "icp_failed"
        if not np.isfinite(self._T_map_odom).all():
            reject_reason = "invalid_solution"
        if not self._health.fresh_scan(self._now(), stamp.nanoseconds):
            # A full yaw search may outlast one scan. Keep a finite solution only
            # as a seed. A separate fresh ICP fit must validate it before motion.
            if self._pending_relocalize is not None and not reject_reason:
                previous = self._T_map_odom
                self._pending_relocalize = None
            reject_reason = "stale_solution"
        if reject_reason:
            self._T_map_odom = previous
        else:
            self._health.success = stamp.nanoseconds
            self._pending_relocalize = None
        self._health.failed = reject_reason
        mx, my, myaw = matrix_to_se2(self._T_map_odom @ T_odom_base)
        self._metrics = {
            "degenerate": res.degenerate,
            "condition_number": round(min(res.condition_number, 1e6), 2),
            "inlier_ratio": round(float(res.inlier_ratio), 3),
            "rmse_m": round(float(res.rmse_m), 4) if math.isfinite(res.rmse_m) else -1.0,
            "reject_reason": reject_reason,
            "map_x": round(mx, 3),
            "map_y": round(my, 3),
            "map_yaw": round(myaw, 3),
        }
        self._publish_tf()

    def _publish_status(self, payload):
        self._status_pub.publish(String(data=json.dumps(payload)))

    def _publish_tf(self) -> None:
        # Latest TF is only a liveness probe. ICP always uses the scan timestamp.
        try:
            latest = self._tf_buffer.lookup_transform(self._odom_frame, self._base_frame, Time())
            odom = Time.from_msg(latest.header.stamp).nanoseconds
            t, q = latest.transform.translation, latest.transform.rotation
            yaw = quat_to_yaw((q.x, q.y, q.z, q.w))
            if not all(math.isfinite(v) for v in (t.x, t.y, yaw)):
                odom = 0
            elif self._last_odom is not None:
                prev, x, y, angle = self._last_odom
                dt = (odom - prev) * 1e-9
                dyaw = math.remainder(yaw - angle, 2 * math.pi)
                if (dt < 0 or math.hypot(x - t.x, y - t.y) > 0.15 + 1.5 * dt
                        or abs(dyaw) > 0.2 + 2.0 * dt):
                    self._health.failed = "odom_jump"
            if odom:
                self._last_odom = odom, t.x, t.y, yaw
        except tf2_ros.TransformException:
            odom = 0
        now = self._now()
        status = self._health.status(now, odom)
        self._publish_status({**self._metrics, **status})
        if not status["localized"]:
            return
        tx, ty, tyaw = matrix_to_se2(self._T_map_odom)
        qx, qy, qz, qw = rpy_to_quat(0.0, 0.0, tyaw)
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        msg.child_frame_id = self._odom_frame
        msg.transform.translation.x = tx
        msg.transform.translation.y = ty
        msg.transform.translation.z = 0.0
        msg.transform.rotation.x = qx
        msg.transform.rotation.y = qy
        msg.transform.rotation.z = qz
        msg.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = G13DLocalizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
