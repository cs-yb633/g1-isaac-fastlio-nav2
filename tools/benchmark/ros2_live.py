"""Wall-clock DDS injector and collector for an isolated ROS 2 Humble container."""

import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Bool, String
from tf2_ros import StaticTransformBroadcaster

from g1_nav_localization.fastlio_bridge_logic import quat_to_yaw, rpy_to_quat
from .replay import CENTER_LIDAR, HEIGHT, Trace, sensor_poses
from .scenarios import DT


def _pose(msg, transform):
    xyz, quat = transform
    msg.position.x, msg.position.y, msg.position.z = map(float, xyz)
    q = msg.orientation
    q.x, q.y, q.z, q.w = map(float, quat)


def _cloud(stamp, points):
    # Undo the real installation transform. The ground filter must transform
    # back via base_footprint -> robot_center at this stamp and /tf_static.
    xyz, quat = CENTER_LIDAR
    sensor = Rotation.from_quat(quat).inv().apply(points - xyz - np.array([0., 0., HEIGHT]))
    msg = PointCloud2(height=1, width=len(sensor), point_step=12, row_step=len(sensor) * 12,
                      is_dense=True, data=sensor.astype("<f4").tobytes())
    msg.header.stamp = stamp
    msg.header.frame_id = "livox_frame"
    msg.fields = [PointField(name=k, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                  for i, k in enumerate("xyz")]
    return msg


class ReplayNode(Node):
    def __init__(self, scenario):
        super().__init__("benchmark_driver")
        self.scenario = scenario
        self.trace = Trace()
        self.index = {}
        self.status = {}
        self.fits = {}
        self.senders = {
            topic: self.create_publisher(cls, topic, 10) for topic, cls in (
                ("/dog_odom", Odometry), ("/Odometry", Odometry), ("/scan_raw", LaserScan),
                ("/utlidar/cloud_livox_mid360", PointCloud2), ("/initialpose", PoseWithCovarianceStamped),
                ("/cmd_vel", Twist), ("/g1/e_stop", Bool),
            )
        }
        self.receivers = [
            self.create_subscription(cls, topic, callback, 256) for topic, cls, callback in (
                ("/odom", Odometry, self.on_odom),
                ("/benchmark/dog_odom", Odometry, lambda m: self.trace.dog.add(self.frame_id(m))),
                ("/scan", LaserScan, self.on_scan),
                ("/g1/obstacle_cloud", PointCloud2, self.on_cloud),
                ("/g1/localization_status", String, self.on_status),
                ("/benchmark/events", String, self.on_event),
            )
        ]
        self.broadcaster = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = "robot_center"
        tf.child_frame_id = "livox_frame"
        t, q = tf.transform.translation, tf.transform.rotation
        t.x, t.y, t.z = CENTER_LIDAR[0]
        q.x, q.y, q.z, q.w = CENTER_LIDAR[1]
        self.broadcaster.sendTransform(tf)

    def frame_id(self, msg):
        return self.index[Time.from_msg(msg.header.stamp).nanoseconds]

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.trace.odom[self.frame_id(msg)] = (p.x, p.y, quat_to_yaw((q.x, q.y, q.z, q.w)))

    def on_scan(self, msg):
        if (msg.header.frame_id == "base_footprint" and np.isfinite(msg.ranges).any()
                and not np.isfinite(np.take(msg.ranges, [30, 270, 450])).any()):
            self.trace.scans.add(self.frame_id(msg))

    def on_cloud(self, msg):
        i = self.frame_id(msg)
        points = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 3)
        if (msg.header.frame_id == "base_footprint" and 0 < len(points) < len(self.scenario.frames[i].cloud)
                and np.min(points[:, 2]) >= 0.14):
            self.trace.clouds.add(i)

    def on_status(self, msg):
        status = json.loads(msg.data)
        self.status[status["stamp_ns"]] = status

    def on_event(self, msg):
        kind, *fields = json.loads(msg.data)
        if kind == "fit":
            stamp, sensor_stamp = fields
            self.fits[stamp] = self.index[sensor_stamp]
        elif kind == "command":
            self.trace.commands.append(fields)
        elif kind == "output":
            self.trace.outputs.append(fields)
        elif kind == "held":
            self.trace.held_violations += 1
        else:
            raise ValueError(f"Unknown observation {kind}")

    def inject(self, i, frame):
        now = self.get_clock().now()
        self.index[now.nanoseconds] = i
        stamp = now.to_msg()
        center, imu = sensor_poses(frame)
        for topic, parent, child, pose in (
            ("/dog_odom", "odom", "robot_center", center),
            ("/Odometry", "camera_init", "body", imu),
        ):
            msg = Odometry(child_frame_id=child)
            msg.header.stamp, msg.header.frame_id = stamp, parent
            _pose(msg.pose.pose, pose)
            self.senders[topic].publish(msg)
        if frame.cloud is not None:
            self.senders["/utlidar/cloud_livox_mid360"].publish(_cloud(stamp, frame.cloud))
        if frame.scan is not None:
            step = 2 * math.pi / len(frame.scan)
            scan = LaserScan(angle_min=-math.pi, angle_max=math.pi-step, angle_increment=step,
                             scan_time=DT, range_min=0.1, range_max=20., ranges=frame.scan.tolist())
            scan.header.frame_id, scan.header.stamp = "base_footprint", stamp
            self.senders["/scan_raw"].publish(scan)
        if frame.estop != (self.trace.estops[-1][1] if self.trace.estops else False):
            msg = Bool(data=frame.estop)
            self.trace.estops.append((time.monotonic(), frame.estop))
            self.senders["/g1/e_stop"].publish(msg)
        if frame.cmd is not None:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = frame.cmd
            self.senders["/cmd_vel"].publish(msg)

    def replay(self, process):
        def pump(deadline, ready=None):
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError(f"ROS node process exited with {process.returncode}")
                if ready and ready():
                    return
                rclpy.spin_once(self, timeout_sec=max(0., min(0.05, deadline - time.monotonic())))
            if ready:
                raise TimeoutError("DDS endpoints or localization status unavailable")

        def connected():
            return (self.status and all(p.get_subscription_count() for p in self.senders.values())
                    and all(self.count_publishers(s.topic_name) for s in self.receivers))

        pump(time.monotonic() + 15, connected)
        if self.scenario.initial_pose:
            x, y, yaw = self.scenario.initial_pose
            initial = PoseWithCovarianceStamped()
            initial.header.frame_id = "map"
            initial.header.stamp = self.get_clock().now().to_msg()
            _pose(initial.pose.pose, ((x, y, 0.), rpy_to_quat(0., 0., yaw)))
            self.senders["/initialpose"].publish(initial)
        pump(time.monotonic() + 0.15)
        start = time.monotonic()
        for i, frame in enumerate(self.scenario.frames):
            pump(start + frame.t)
            self.inject(i, frame)
        pump(start + self.scenario.frames[-1].t + 0.2)
        for stamp, i in self.fits.items():
            status = self.status[stamp]
            self.trace.estimates[i] = tuple(status[k] for k in ("map_x", "map_y", "map_yaw"))
            self.trace.degenerate[i] = status["degenerate"]
        return self.trace


def live(scenario, pcd):
    if os.getenv("ROS_DOMAIN_ID") != "84" or os.getenv("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("Use ROS_DOMAIN_ID=84 and ROS_LOCALHOST_ONLY=1 inside an isolated container")
    rclpy.init(args=[])
    node = None
    try:
        node = ReplayNode(scenario)
        process = subprocess.Popen(
            [sys.executable, "-m", "tools.benchmark.live_nodes", str(Path(pcd).resolve())],
            cwd=Path(__file__).resolve().parents[2], stdin=subprocess.PIPE,
        )
        try:
            trace = node.replay(process)
        finally:
            process.stdin.close()
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if process.returncode:
            raise RuntimeError(f"ROS node process exited with {process.returncode}")
        return trace
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
