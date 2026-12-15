"""Read-only /cmd_vel vs /odom recorder and offline analyzer for G1 MPPI/braking calibration."""

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time

from .vel_calibration_logic import CSV_FIELDS, analyze_calibration_csv


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _record(output_path: Path, duration_sec: float, cmd_topic: str, odom_topic: str) -> int:
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.node import Node

    rclpy.init()
    node = Node("g1_vel_calibrator_recorder")
    latest_cmd = [0.0, 0.0, 0.0]
    rows_written = [0]

    output_path.parent.mkdir(parents=True, exist_ok=True)
    stream = output_path.open("w", newline="", encoding="utf-8")
    writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS)
    writer.writeheader()

    def on_cmd(msg: Twist):
        latest_cmd[0] = float(msg.linear.x)
        latest_cmd[1] = float(msg.linear.y)
        latest_cmd[2] = float(msg.angular.z)

    def on_odom(msg: Odometry):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        writer.writerow({
            "stamp_sec": f"{stamp:.6f}",
            "cmd_vx": f"{latest_cmd[0]:.5f}",
            "cmd_vy": f"{latest_cmd[1]:.5f}",
            "cmd_wz": f"{latest_cmd[2]:.5f}",
            "odom_vx": f"{msg.twist.twist.linear.x:.5f}",
            "odom_vy": f"{msg.twist.twist.linear.y:.5f}",
            "odom_wz": f"{msg.twist.twist.angular.z:.5f}",
            "odom_x": f"{msg.pose.pose.position.x:.5f}",
            "odom_y": f"{msg.pose.pose.position.y:.5f}",
            "odom_yaw": f"{_quat_to_yaw(msg.pose.pose.orientation):.5f}",
        })
        rows_written[0] += 1

    node.create_subscription(Twist, cmd_topic, on_cmd, 20)
    node.create_subscription(Odometry, odom_topic, on_odom, 20)

    deadline = time.monotonic() + duration_sec
    try:
        print(f"Recording read-only /cmd_vel vs /odom to {output_path} for {duration_sec:.1f}s...", flush=True)
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        stream.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    print(f"Saved {rows_written[0]} samples to {output_path}")
    return 0


def main(args=None) -> int:
    parser = argparse.ArgumentParser(
        description="Read-only G1 velocity tracking & braking-distance calibration tool."
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_rec = sub.add_parser("record", help="Passively record /cmd_vel and /odom to CSV")
    p_rec.add_argument("--output", default="runtime/vel_calibration.csv")
    p_rec.add_argument("--duration", type=float, default=30.0)
    p_rec.add_argument("--cmd-topic", default="/cmd_vel")
    p_rec.add_argument("--odom-topic", default="/odom")

    p_ana = sub.add_parser("analyze", help="Analyze recorded CSV and output recommended MPPI/stop params")
    p_ana.add_argument("--input", required=True)
    p_ana.add_argument("--footprint-front-x", type=float, default=0.24)

    opts = parser.parse_args(args)
    try:
        if opts.command == "record":
            return _record(Path(opts.output), opts.duration, opts.cmd_topic, opts.odom_topic)
        report = analyze_calibration_csv(Path(opts.input), footprint_front_x_m=opts.footprint_front_x)
        print(json.dumps(report, indent=2))
        return 0
    except Exception as error:  # noqa: BLE001
        print(f"ERROR: {error}", file=sys.stderr)
        return 2
