"""Read-only live diagnostic to verify G1 Mid-360 frame and orientation."""

import argparse
import json
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

from .lidar_check_logic import analyze_lidar_points


def _extract_xyz_from_cloud(msg: PointCloud2, stride: int = 4):
    offsets = {}
    for field in msg.fields:
        if field.name in ("x", "y", "z") and field.datatype == PointField.FLOAT32:
            offsets[field.name] = field.offset
    if len(offsets) != 3:
        raise RuntimeError(
            "PointCloud2 does not expose float32 x/y/z fields: "
            + str([f.name for f in msg.fields])
        )
    endian = ">" if msg.is_bigendian else "<"
    ox, oy, oz = offsets["x"], offsets["y"], offsets["z"]
    step = msg.point_step
    data = memoryview(msg.data)
    total_points = msg.width * msg.height
    points = []
    for i in range(0, total_points, max(1, stride)):
        base = i * step
        if base + max(ox, oy, oz) + 4 > len(data):
            break
        x = struct.unpack_from(endian + "f", data, base + ox)[0]
        y = struct.unpack_from(endian + "f", data, base + oy)[0]
        z = struct.unpack_from(endian + "f", data, base + oz)[0]
        points.append((x, y, z))
    return points


class G1LidarCheckNode(Node):
    def __init__(self, topic: str, max_frames: int):
        super().__init__("g1_lidar_check")
        self.max_frames = max_frames
        self.frames = 0
        self.frame_ids = set()
        self.points = []
        self._sub = self.create_subscription(
            PointCloud2, topic, self._on_cloud, qos_profile_sensor_data
        )

    def _on_cloud(self, msg: PointCloud2):
        if self.frames >= self.max_frames:
            return
        self.frames += 1
        self.frame_ids.add(msg.header.frame_id)
        self.points.extend(_extract_xyz_from_cloud(msg, stride=4))


def main(args=None):
    parser = argparse.ArgumentParser(
        description="Inspect live /utlidar/cloud_livox_mid360 orientation on real G1."
    )
    parser.add_argument("--topic", default="/utlidar/cloud_livox_mid360")
    parser.add_argument("--frames", type=int, default=5)
    parser.add_argument("--timeout-sec", type=float, default=8.0)
    opts = parser.parse_args(args)

    rclpy.init()
    node = G1LidarCheckNode(opts.topic, opts.frames)
    deadline = time.monotonic() + opts.timeout_sec
    try:
        while rclpy.ok() and node.frames < opts.frames and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        frames = node.frames
        frame_ids = sorted(node.frame_ids)
        points = node.points
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if frames == 0:
        print(
            json.dumps(
                {
                    "status": "no_data",
                    "topic": opts.topic,
                    "message": "No PointCloud2 received before timeout; check network interface, ROS_DOMAIN_ID, and G1 LiDAR service.",
                },
                indent=2,
            )
        )
        return 2

    report = analyze_lidar_points(points)
    report["topic"] = opts.topic
    report["frames_sampled"] = frames
    report["frame_ids"] = frame_ids
    print(json.dumps(report, indent=2, sort_keys=True))
    return 0 if report.get("recommended_profile") else 1
