"""Replay paired synthetic odometry and scans through T1 over isolated ROS 2 DDS."""

import argparse
import json
import os
import socket
import time
from pathlib import Path

import numpy as np
import rclpy
from g1_nav_slam_backend.g1_pgo_node import G1PgoNode
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as NavPath
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_srvs.srv import Trigger


def run(scans, output):
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or {
        name for _, name in socket.if_nameindex()
    } != {"lo"}:
        raise RuntimeError("Use --network none and ROS_LOCALHOST_ONLY=1")
    data = np.load(scans)
    points, offsets, timestamps = data["points"], data["offsets"], data["time"]
    output.mkdir(parents=True, exist_ok=False)
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            f"output_dir:={output.absolute()}",
            "-p",
            "keyframe_translation_m:=0.22",
            "-p",
            "keyframe_rotation_rad:=0.24",
            "-p",
            "min_keyframe_gap:=32",
            "-p",
            "max_range:=8.0",
        ]
    )
    backend = G1PgoNode()
    peer = Node("lab_replay")
    ex = SingleThreadedExecutor()
    ex.add_node(peer)
    ex.add_node(backend)
    odom = peer.create_publisher(Odometry, "/Odometry", 10)
    cloud = peer.create_publisher(PointCloud2, "/cloud_registered_body", 10)
    history = []

    def path_callback(msg):
        pose = []
        for item in msg.poses:
            p, q = item.pose.position, item.pose.orientation
            pose.append([p.x, p.y, 2 * np.arctan2(q.z, q.w)])
        s = msg.poses[-1].header.stamp
        history.append(
            dict(
                time=round(s.sec + s.nanosec * 1e-9, 3),
                poses=pose,
                loops=backend._snapshot["accepted_loops"],
            )
        )

    peer.create_subscription(NavPath, "/g1/pgo_path", path_callback, 20)
    save = peer.create_client(Trigger, "/g1/pgo/optimize_and_save")

    def wait(predicate):
        deadline = time.monotonic() + 30
        while not predicate():
            if backend._fatal or backend._invalid or backend._dropped:
                raise RuntimeError((backend._fatal, backend._invalid, backend._dropped))
            if time.monotonic() > deadline:
                raise TimeoutError(backend._snapshot)
            ex.spin_once(timeout_sec=0.002)

    try:
        wait(
            lambda: (
                save.service_is_ready()
                and odom.get_subscription_count()
                and cloud.get_subscription_count()
                and peer.count_publishers("/g1/pgo_path")
            )
        )
        for i, (sample, xyz, q) in enumerate(
            zip(timestamps, data["odom"], data["quat"])
        ):
            msg = Odometry(child_frame_id="body")
            msg.header.frame_id = "camera_init"
            ns = round(float(sample) * 1e9)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
            p, quat = msg.pose.pose.position, msg.pose.pose.orientation
            p.x, p.y, p.z = map(float, xyz)
            quat.x, quat.y, quat.z, quat.w = map(float, q)
            rows = points[offsets[i] : offsets[i + 1]]
            scan = PointCloud2(
                height=1,
                width=len(rows),
                point_step=12,
                row_step=12 * len(rows),
                data=rows.astype("<f4").tobytes(),
                is_dense=True,
            )
            scan.header.stamp, scan.header.frame_id = msg.header.stamp, "body"
            scan.fields = [
                PointField(name=k, offset=4 * j, datatype=PointField.FLOAT32, count=1)
                for j, k in enumerate("xyz")
            ]
            odom.publish(msg)
            cloud.publish(scan)
            # Pace by actual completion, never by a wall-clock estimate. The node
            # undertakes all keyframe selection, loop verification and optimization.
            wait(lambda: backend._last_odom_stamp >= sample - 1e-7)
            backend._worker.submit(lambda: None).result(timeout=30)
            wait(lambda: len(history) == backend._snapshot["keyframes"])
            if (i + 1) % 50 == 0:
                print(i + 1, backend._snapshot, flush=True)
        future = save.call_async(Trigger.Request())
        wait(future.done)
        result = future.result()
        if not result.success:
            raise RuntimeError(result.message)
        report = json.loads(result.message)
        (output / "history.json").write_text(json.dumps(history[: report["keyframes"]]))
        poses = np.loadtxt(
            output / "trajectory_pgo.csv", delimiter=",", skiprows=1, ndmin=2
        )
        indices = np.rint(poses[:, 4] * 10).astype(int) - 1
        assert np.allclose(timestamps[indices], poses[:, 4])
        truth = data["truth"][indices, :2]

        def ate(xy):
            return float(np.sqrt(np.mean(np.sum((xy - truth) ** 2, axis=1))))

        summary = dict(
            samples=len(timestamps),
            returns=len(points),
            keyframes=len(indices),
            invalid_pairs=backend._invalid,
            dropped_pairs=backend._dropped,
            loops=report["accepted_loops"],
            map_points=report["map_points"],
            ate_raw_m=ate(data["odom"][indices, :2]),
            ate_pgo_m=ate(poses[:, :2]),
            injected_end_drift_m=float(
                np.linalg.norm(data["odom"][-1, :2] - data["truth"][-1, :2])
            ),
            first_loop_s=next((row["time"] for row in history if row["loops"]), None),
        )
        summary["passed"] = bool(
            report["converged"]
            and summary["loops"] > 0
            and summary["ate_pgo_m"] < min(0.05, summary["ate_raw_m"])
            and not backend._dropped
            and not backend._invalid
        )
        print(json.dumps(summary, indent=2))
        (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        return int(not summary["passed"])
    finally:
        ex.shutdown()
        peer.destroy_node()
        backend.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scans", type=Path)
    parser.add_argument("output", type=Path)
    raise SystemExit(run(**vars(parser.parse_args())))
