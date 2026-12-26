"""Stamped D435 depth/cloud processing into local obstacles and drop warnings."""

from collections import deque
from dataclasses import fields

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Bool
import tf2_ros

from .d435_depth_processor import (
    D435_RPY, D435_XYZ, DepthConfig, d435_transform, filter_points, image_to_xyz,
)
from .ground_plane_ransac import GroundConfig, GroundSegmenter
from .ros_cloud import make_cloud, read_xyz


def _matrix(transform):
    q, t = transform.rotation, transform.translation
    mat = np.eye(4)
    mat[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    mat[:3, 3] = [t.x, t.y, t.z]
    if not np.isfinite(mat).all():
        raise ValueError("non-finite TF")
    return mat


class G1D435ObstacleNode(Node):
    def __init__(self, **kwargs):
        super().__init__("g1_d435_obstacle", **kwargs)

        def param(name, default):
            return self.declare_parameter(name, default).value

        self._frame = param("output_frame", "base_footprint")
        self._torso = param("torso_frame", "torso_link")
        self._center = param("center_frame", "robot_center")
        self._nominal_z = param("nominal_base_height_m", 0.726)
        if not np.isfinite(self._nominal_z) or self._nominal_z <= 0:
            raise ValueError("invalid nominal robot center height")
        link = param("camera_link_frame", "d435_link")
        optical = param("optical_frame", "camera_depth_optical_frame")
        names = (self._frame, self._torso, self._center, link, optical)
        if len(set(names)) != len(names) or any(not f or f.startswith("/") for f in names):
            raise ValueError("expected distinct, nonempty TF frames without leading /")
        self._non_optical = names[:-1]
        self._mounts = {}
        xyz = param("d435_xyz", list(D435_XYZ))
        rpy = param("d435_rpy", list(D435_RPY))
        if param("use_extrinsics_fallback", True):
            self._mounts = {
                link: d435_transform(xyz, rpy),
                optical: d435_transform(xyz, rpy, optical=True),
            }
        self._stride = param("pixel_stride", 4)
        self._max_age_ns = int(param("max_age_sec", 0.5) * 1e9)
        self._info_slop_ns = int(param("camera_info_slop_sec", 0.1) * 1e9)
        if self._stride < 1 or self._max_age_ns <= 0 or self._info_slop_ns < 0:
            raise ValueError("invalid pixel stride, sample age or CameraInfo tolerance")

        def config(cls):
            return cls(**{f.name: param(f.name, f.default) for f in fields(cls)})

        self._depth = config(DepthConfig)
        self._ground = GroundSegmenter(config(GroundConfig))
        self._buffer = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(self._buffer, self)
        self._pending = deque(maxlen=8)
        self._infos = deque(maxlen=16)
        self._last_now = self._last_stamp = 0
        self._ground_pub = self.create_publisher(
            PointCloud2, param("ground_topic", "/g1/d435_ground_cloud"), 5
        )
        self._cloud_pub = self.create_publisher(
            PointCloud2, param("output_topic", "/g1/d435_obstacle_cloud"), 5
        )
        self._warning_pub = self.create_publisher(
            Bool, param("warning_topic", "/g1/negative_obstacle_warning"), 5
        )
        mode = param("input_mode", "image")
        image_topic = param("image_topic", "/camera/depth/image_rect_raw")
        info_topic = param("camera_info_topic", "/camera/depth/camera_info")
        cloud_topic = param("cloud_topic", "/camera/depth/color/points")
        if mode == "image":
            self.create_subscription(
                CameraInfo, info_topic, self._enqueue, qos_profile_sensor_data
            )
            self.create_subscription(Image, image_topic, self._enqueue, qos_profile_sensor_data)
        elif mode == "pointcloud":
            self.create_subscription(
                PointCloud2, cloud_topic, self._enqueue, qos_profile_sensor_data
            )
        else:
            raise ValueError("input_mode must be image or pointcloud")
        self.create_timer(0.02, self._filter_ready)

    def _now_ns(self):
        now = self.get_clock().now().nanoseconds
        if now < self._last_now:
            self._buffer.clear()  # dynamic TF belongs to the previous simulation epoch
            self._pending.clear()
            self._infos.clear()
            self._last_stamp = 0
            self._ground.reset()
        self._last_now = now
        return now

    def _enqueue(self, msg):
        frame, stamp = msg.header.frame_id, msg.header.stamp
        if not frame or frame.startswith("/") or stamp.sec < 0 or stamp.nanosec >= 10**9:
            return
        if isinstance(msg, Image) and frame in self._non_optical:
            self.get_logger().warning(
                "Expected an optical frame for depth", throttle_duration_sec=5.0
            )
            return
        ns = stamp.sec * 10**9 + stamp.nanosec
        if ns <= 0 or not 0 <= self._now_ns() - ns <= self._max_age_ns:
            return
        if isinstance(msg, CameraInfo):
            self._infos.append((ns, msg))
        elif ns > self._last_stamp:
            self._pending.append((ns, msg))

    def _transform(self, frame, stamp):
        try:
            tf = self._buffer.lookup_transform(self._frame, frame, stamp)
            return _matrix(tf.transform)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException):
            # Only replace the fixed joint. A late dynamic TF must still catch up.
            if frame not in self._mounts:
                raise
            torso = self._buffer.lookup_transform(self._frame, self._torso, stamp)
            return _matrix(torso.transform) @ self._mounts[frame]

    def _foot_height(self, stamp):
        # The planar odometry bridge leaves vertical motion on robot_center.
        # Depth-only simulations may omit this frame. If a dynamic sample is
        # merely late, let the normal TF queue wait for it, never use latest.
        try:
            center = self._buffer.lookup_transform(self._frame, self._center, stamp)
        except tf2_ros.LookupException:
            return None
        return _matrix(center.transform)[2, 3] - self._nominal_z

    def _filter_ready(self):
        # Do not block TF or CameraInfo callbacks. Process at most one ready frame
        # per tick, allowing a bad frame ID to expire without starving good data.
        now = self._now_ns()
        for _ in range(len(self._pending)):
            ns, msg = self._pending.popleft()
            if ns <= self._last_stamp or not 0 <= now - ns <= self._max_age_ns:
                continue
            info = None
            if isinstance(msg, Image):
                _, info = max(
                    ((t, m) for t, m in self._infos
                     if m.header.frame_id == msg.header.frame_id
                     and 0 <= ns - t <= self._info_slop_ns),
                    default=(0, None), key=lambda pair: pair[0],
                )
                if info is None:
                    self._pending.append((ns, msg))
                    continue
            try:
                stamp = Time.from_msg(msg.header.stamp)
                tf = self._transform(msg.header.frame_id, stamp)
                foot_z = self._foot_height(stamp)
                if info is not None:
                    points = image_to_xyz(msg, info, self._stride)
                else:
                    points = read_xyz(msg)
                points = np.einsum("ij,kj->ki", tf[:3, :3], points) + tf[:3, 3]
                points = filter_points(points, self._depth, foot_z=foot_z)
                if not len(points):
                    # Break any drop streak without publishing a false all-clear.
                    self._ground.segment(points, foot_z=foot_z, stamp_ns=ns)
                    continue
            except tf2_ros.TransformException as exc:
                if now - ns > self._max_age_ns // 2:
                    self.get_logger().warning(
                        f"Waiting for stamped TF: {exc}", throttle_duration_sec=5.0
                    )
                self._pending.append((ns, msg))
                continue
            except ValueError as exc:
                self.get_logger().warning(
                    f"Dropping invalid depth sample: {exc}", throttle_duration_sec=2.0
                )
                continue

            if ns - self._last_stamp > self._max_age_ns:
                self._ground.reset()
            result = self._ground.segment(points, foot_z=foot_z, stamp_ns=ns)
            if not 0 <= self._now_ns() - ns <= self._max_age_ns:
                self._ground.reset()
                return
            self._last_stamp = ns
            if result.fallback:
                self.get_logger().warning(
                    "No reliable floor fit, using previous or nominal plane",
                    throttle_duration_sec=5.0,
                )
            obstacles = np.vstack((result.obstacles, result.virtual_obstacles))
            if self._ground_pub.get_subscription_count():
                self._ground_pub.publish(make_cloud(result.inliers, msg.header.stamp, self._frame))
            self._cloud_pub.publish(make_cloud(obstacles, msg.header.stamp, self._frame))
            warning = len(result.virtual_obstacles) > 0
            self._warning_pub.publish(Bool(data=warning))
            if warning:
                self.get_logger().warning("Possible drop ahead", throttle_duration_sec=1.0)
            return


def main(args=None):
    rclpy.init(args=args)
    node = G1D435ObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
