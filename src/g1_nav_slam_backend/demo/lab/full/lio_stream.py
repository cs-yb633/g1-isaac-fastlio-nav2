"""Run the upstream estimator with Livox CustomMsg and Imu in a local-only ROS domain."""

import math
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

import numpy as np
import yaml
from builtin_interfaces.msg import Time
from g1_nav_localization.pcd_io import unpack_xyz_pointcloud2
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import Imu, PointCloud2


def stamp(t):
    s, n = divmod(round(float(t) * 1e9), 10**9)
    return Time(sec=s, nanosec=n)


def seconds(s):
    return s.sec + s.nanosec * 1e-9


def level(meas):
    x, y, z = meas["imu"][:, 3:].mean(0)
    return [math.atan2(y, z), math.atan2(-x, math.hypot(y, z)), 0.0]


def guard():
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or {
        n for _, n in socket.if_nameindex()
    } != {"lo"}:
        raise RuntimeError("Requires --network none and loopback-only ROS")


class Frontend:
    def __init__(self, root, extra=None):
        guard()
        self.root = root
        self.node = Node("lab_instruments")
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        if extra is not None:
            self.ex.add_node(extra)
        self.imu = self.node.create_publisher(Imu, "/livox/imu", 100)
        self.lidar = self.node.create_publisher(CustomMsg, "/livox/lidar", 10)
        self.odom = self.cloud = None
        self.node.create_subscription(
            Odometry, "/Odometry", lambda m: setattr(self, "odom", m), 20
        )
        self.node.create_subscription(
            PointCloud2,
            "/cloud_registered_body",
            lambda m: setattr(self, "cloud", m),
            20,
        )
        self.rows = []
        self.sent = 0
        self.returns = 0
        cfg = yaml.safe_load(
            Path("/ws/src/g1_nav_bringup/config/fast_lio_mid360.yaml").read_text()
        )
        p = cfg["/**"]["ros__parameters"]
        p["common"].update(lid_topic="/livox/lidar", imu_topic="/livox/imu")
        p["preprocess"]["lidar_type"] = 1
        p["pcd_save"]["pcd_save_en"] = False
        p.update(
            filter_size_surf=0.15,
            filter_size_map=0.15,
            point_filter_num=1,
            max_iteration=4,
        )
        p["publish"]["map_en"] = False
        config = root / "frontend.yaml"
        config.write_text(yaml.safe_dump(cfg))
        self.log = (root / "fastlio.log").open("w")
        self.proc = subprocess.Popen(
            [
                "/lio/install/lib/fast_lio/fastlio_mapping",
                "--ros-args",
                "--params-file",
                str(config),
            ],
            stdout=self.log,
            stderr=subprocess.STDOUT,
        )
        self.wait(
            lambda: (
                self.lidar.get_subscription_count()
                and self.imu.get_subscription_count()
                and self.node.count_publishers("/Odometry")
                and self.node.count_publishers("/cloud_registered_body")
            )
        )
        self.spin(0.35)

    def wait(self, ready, timeout=15.0):
        end = time.monotonic() + timeout
        while not ready():
            if self.proc.poll() is not None:
                raise RuntimeError("FAST-LIO exited, see fastlio.log")
            if time.monotonic() > end:
                raise TimeoutError(f"ROS wait failed after {self.sent} input scans")
            self.ex.spin_once(timeout_sec=0.002)

    def spin(self, dt):
        end = time.monotonic() + dt
        while time.monotonic() < end:
            self.ex.spin_once(timeout_sec=0.002)

    def ingest(self, meas):
        t = float(meas["t"])
        points = meas["points"]
        self.returns += len(points)
        msg = CustomMsg()
        msg.header.stamp = stamp(t)
        msg.header.frame_id = "livox_frame"
        msg.timebase = round(t * 1e9)
        # The last hardware tick lies 1 us before the final IMU reading.
        msg.points = [
            CustomPoint(
                x=x,
                y=y,
                z=z,
                reflectivity=100,
                line=i % 4,
                tag=16,
                offset_time=max(0, int(k) * 5000000 - 1000),
            )
            for i, (x, y, z, k) in enumerate(points.tolist())
        ]
        msg.point_num = len(msg.points)
        self.lidar.publish(msg)
        for k, row in enumerate(meas["imu"]):
            m = Imu()
            m.header.frame_id = "livox_imu"
            m.header.stamp = stamp(t + k * 0.005)
            m.orientation_covariance[0] = -1.0
            g, a = m.angular_velocity, m.linear_acceleration
            g.x, g.y, g.z, a.x, a.y, a.z = map(float, row)
            self.imu.publish(m)
            if k % 5 == 4:
                self.spin(0.001)
        self.sent += 1
        if self.sent <= 3:
            self.spin(0.065)
            return None
        self.wait(
            lambda: all(
                m and seconds(m.header.stamp) > t + 0.09
                for m in [self.cloud, self.odom]
            ),
            5.0,
        )
        s = seconds(self.odom.header.stamp)
        if (
            abs(s - t - 0.095) > 2e-5
            or self.odom.header.stamp != self.cloud.header.stamp
        ):
            raise ValueError((t, s, "unexpected FAST-LIO timestamp"))
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        row = [s, p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if not np.isfinite(row).all() or max(abs(v) for v in row[1:4]) > 1000:
            raise ValueError(row)
        self.rows.append(row)
        return s, np.array(row[1:4]), R.from_quat(row[4:])

    def local_points(self):
        m = self.cloud
        return unpack_xyz_pointcloud2(
            bytes(m.data), m.fields, m.point_step, m.width * m.height, m.is_bigendian
        )

    def close(self):
        np.savetxt(
            self.root / "fastlio.csv",
            self.rows,
            delimiter=",",
            header="time,x,y,z,qx,qy,qz,qw",
            comments="",
        )
        self.proc.send_signal(signal.SIGINT)
        try:
            self.proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        self.log.close()
        self.ex.shutdown()
        self.node.destroy_node()
        if self.proc.returncode not in (0, -signal.SIGINT):
            raise RuntimeError(("FAST-LIO exit", self.proc.returncode))
