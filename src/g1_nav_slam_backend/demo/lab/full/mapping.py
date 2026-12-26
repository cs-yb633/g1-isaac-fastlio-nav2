"""Feed the physics-derived sensor log to FAST-LIO2 and the online G1 PGO backend."""

import json
from pathlib import Path

import numpy as np
import rclpy
from g1_nav_slam_backend.g1_pgo_node import G1PgoNode
from nav_msgs.msg import Path as NavPath
from std_srvs.srv import Trigger

from lio_stream import Frontend, level, seconds


def run(root):
    records = sorted((root / "raw").glob("*.npz"))
    angles = level(np.load(records[0]))
    output = root / "pgo"
    output.mkdir()
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            f"output_dir:={output}",
            "-p",
            "keyframe_translation_m:=0.22",
            "-p",
            "keyframe_rotation_rad:=0.24",
            "-p",
            "min_keyframe_gap:=32",
            "-p",
            "max_range:=8.0",
            "-p",
            f"world_to_level_rpy:={angles}",
        ]
    )
    backend = G1PgoNode()
    front = Frontend(root, backend)
    history = []

    def path(msg):
        poses = []
        for item in msg.poses:
            p, q = item.pose.position, item.pose.orientation
            poses.append([p.x, p.y, 2 * np.arctan2(q.z, q.w)])
        history.append(
            dict(
                time=seconds(msg.poses[-1].header.stamp),
                poses=poses,
                loops=backend._snapshot["accepted_loops"],
            )
        )

    front.node.create_subscription(NavPath, "/g1/pgo_path", path, 30)
    save = front.node.create_client(Trigger, "/g1/pgo/optimize_and_save")
    try:
        front.wait(
            lambda: (
                save.service_is_ready() and front.node.count_publishers("/g1/pgo_path")
            )
        )
        for i, f in enumerate(records):
            with np.load(f) as raw:
                state = front.ingest(raw)
            if state is None:
                continue
            s, xyz, _ = state
            front.wait(
                lambda: (
                    backend._last_odom_stamp >= s - 1e-6
                    or backend._invalid
                    or backend._fatal
                )
            )
            backend._worker.submit(lambda: None).result(timeout=20)
            if backend._invalid or backend._fatal or backend._dropped:
                raise RuntimeError((backend._fatal, backend._invalid, backend._dropped))
            front.wait(lambda: len(history) == backend._snapshot["keyframes"])
            if i % 25 == 0:
                print(i, xyz.round(3), backend._snapshot, flush=True)
        fut = save.call_async(Trigger.Request())
        front.wait(fut.done, 60)
        if not fut.result().success:
            raise RuntimeError(fut.result().message)
        report = json.loads(fut.result().message)
        (output / "history.json").write_text(json.dumps(history[: report["keyframes"]]))
        summary = dict(
            level_rpy=angles,
            input_scans=front.sent,
            imu_samples=front.sent * 20,
            returns=front.returns,
            fastlio_outputs=len(front.rows),
            invalid_pairs=backend._invalid,
            dropped_pairs=backend._dropped,
            loops=report["accepted_loops"],
            keyframes=report["keyframes"],
            map_points=report["map_points"],
            first_loop_s=next((x["time"] for x in history if x["loops"]), None),
        )
        print(json.dumps(summary, indent=2))
        (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        if (
            not report["converged"]
            or len(front.rows) != len(records) - 3
            or not summary["loops"]
        ):
            raise RuntimeError(
                "Missing estimator outputs, convergence or loop constraints"
            )
    finally:
        front.close()
        backend.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run(Path("/runlab/survey"))
