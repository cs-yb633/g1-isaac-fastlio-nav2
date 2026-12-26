"""Drive a second MuJoCo run using the final Nav2 cmd_vel and live FAST-LIO2 estimates."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
import rclpy
from g1_nav_localization.fastlio_bridge_logic import FastLioOdomBridge, quat_to_yaw
from g1_nav_localization.icp_3d_logic import (
    MapCloudIndex,
    icp_register_3d,
    matrix_to_se2,
    se2_to_matrix,
)
from g1_nav_localization.pcd_io import load_pcd_xyz, voxel_downsample
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from lio_stream import Frontend, guard, level, stamp
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as NavPath
from rclpy.action import ActionClient
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

# Independent map-frame destinations. No reference route or simulator pose input.
GOALS = [
    [2.45, -0.44, -0.45],
    [1.05, -2.38, -2.35],
    [-0.70, -1.20, 2.65],
    [0.0, 0.0, 0.0],
]
ZERO = [0.0, 0.0, 0.0]


def tf(parent, child, now, xyyaw):
    v = TransformStamped()
    v.header.frame_id = parent
    v.header.stamp = now
    v.child_frame_id = child
    x, y, yaw = xyyaw
    v.transform.translation.x = float(x)
    v.transform.translation.y = float(y)
    v.transform.rotation.z = math.sin(yaw / 2)
    v.transform.rotation.w = math.cos(yaw / 2)
    return v


class Tracker:
    def __init__(self, folder, angles, front):
        self.front = front
        self.rotation = R.from_euler("xyz", angles)
        self.floor = json.loads((folder / "grid.json").read_text())[
            "estimated_floor_z_m"
        ]
        self.index = MapCloudIndex(
            voxel_downsample(load_pcd_xyz(folder / "survey/pgo/map_3d_pgo.pcd"), 0.10)
        )
        self.bridge = FastLioOdomBridge(
            anchor_origin=False,
            base_to_lidar_xyz=(-0.00368, 0.00003, 0.472434),
            imu_to_lidar_xyz=(-0.011, -0.02329, 0.04412),
        )
        self.correction = np.eye(4)
        self.last_lock = -100.0
        self.icp = []
        n = front.node
        self.tf = TransformBroadcaster(n)
        self.odom = n.create_publisher(Odometry, "/odom", 10)
        self.scan = n.create_publisher(LaserScan, "/scan", 10)
        self.clock = n.create_publisher(Clock, "/clock", 10)

    def update(self, state):
        t, p, q = state
        q = self.rotation * q
        p = self.rotation.apply(p)
        (xyz, quat), _, tw = self.bridge.update(t, p, q.as_quat())
        od = [xyz[0], xyz[1], quat_to_yaw(quat)]
        T = se2_to_matrix(*od)
        # De-skewed points are in the IMU frame. Preserve relative height for scan-to-map ICP.
        pts = (q.apply(self.front.local_points()) + p - T[:3, 3]) @ T[:3, :3]
        if t - self.last_lock > 0.299:
            src = voxel_downsample(pts, 0.13)
            res = icp_register_3d(
                src,
                self.index,
                self.correction @ T,
                max_iterations=10,
                max_correspondence_dist=0.32,
                min_inlier_ratio=0.6,
                max_rmse_m=0.14,
            )
            corr = res.transform_4x4 @ np.linalg.inv(T)
            delta = matrix_to_se2(corr @ np.linalg.inv(self.correction))
            valid = (
                res.converged
                and not res.degenerate
                and math.hypot(*delta[:2]) < 0.25
                and abs(delta[2]) < 0.25
            )
            self.icp.append([t, res.rmse_m, res.inlier_ratio, bool(valid)])
            if valid:
                self.correction = (
                    se2_to_matrix(*(0.55 * np.array(delta))) @ self.correction
                )
                self.last_lock = t
        if t - self.last_lock > 0.75:
            raise RuntimeError(("ICP unlocked", self.icp[-2:]))
        pose = list(matrix_to_se2(self.correction @ T))
        ts = stamp(t)
        link = tf("odom", "base_footprint", ts, od)
        self.tf.sendTransform(
            [tf("map", "odom", ts, matrix_to_se2(self.correction)), link]
        )
        o = Odometry(child_frame_id="base_footprint")
        o.header = link.header
        o.pose.pose.position.x = float(od[0])
        o.pose.pose.position.y = float(od[1])
        o.pose.pose.orientation = link.transform.rotation
        o.twist.twist.linear.x = float(tw.vx)
        o.twist.twist.linear.y = float(tw.vy)
        o.twist.twist.angular.z = float(tw.wz)
        self.odom.publish(o)
        active = pts[(pts[:, 2] > self.floor + 0.14) & (pts[:, 2] < self.floor + 1.65)]
        r = np.linalg.norm(active[:, :2], axis=1)
        ids = (
            np.rint(
                (np.arctan2(active[:, 1], active[:, 0]) + math.pi) * 360 / math.tau
            ).astype(int)
            % 360
        )
        ranges = np.full(360, np.inf)
        np.minimum.at(ranges, ids, r)
        if np.isfinite(ranges).sum() < 50:
            raise RuntimeError("Insufficient laser coverage")
        scan = LaserScan(
            angle_min=-math.pi,
            angle_max=math.pi - math.tau / 360,
            angle_increment=math.tau / 360,
            range_min=0.25,
            range_max=8.0,
            ranges=ranges.tolist(),
            scan_time=0.1,
        )
        scan.header.frame_id = "base_footprint"
        scan.header.stamp = ts
        self.scan.publish(scan)
        ok = np.isfinite(ranges)
        a = np.flatnonzero(ok) * scan.angle_increment + scan.angle_min
        self.scan_xy = np.column_stack(
            (ranges[ok] * np.cos(a), ranges[ok] * np.sin(a))
        ).tolist()
        self.clock.publish(Clock(clock=ts))
        return pose


class Mission:
    def __init__(self, front, goals=GOALS):
        self.goals = goals
        self.front = front
        n = front.node
        self.nav = ActionClient(n, NavigateToPose, "/navigate_to_pose")
        self.lifecycle = n.create_client(GetState, "/bt_navigator/get_state")
        self.probe = self.sent = self.result = None
        self.completed = []
        self.goal = None
        self.ready_at = 0.0
        self.plan = None
        self.plan_count = 0
        self.cmd = ZERO
        self.cmd_at = -10.0
        self.t = 0.0
        self.count = 0
        self.raw_cmd = self.smoothed = ZERO

        def observe(field):
            def callback(msg):
                setattr(self, field, [msg.linear.x, msg.linear.y, msg.angular.z])

            return callback

        n.create_subscription(Twist, "/cmd_vel_nav", observe("raw_cmd"), 10)
        n.create_subscription(Twist, "/cmd_vel_smoothed", observe("smoothed"), 10)

        def receive(msg):
            self.cmd = [msg.linear.x, msg.linear.y, msg.angular.z]
            self.cmd_at = self.t
            self.count += 1

        def route(msg):
            if len(msg.poses) > 1:
                self.plan = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]
                self.plan_count += 1

        n.create_subscription(Twist, "/cmd_vel", receive, 10)
        n.create_subscription(NavPath, "/plan", route, 10)

    def update(self, t, pose):
        if self.sent and self.sent.done() and not self.result:
            ticket = self.sent.result()
            if not ticket.accepted:
                raise RuntimeError("Nav2 rejected goal")
            self.result = ticket.get_result_async()
        if self.result and self.result.done():
            status = self.result.result().status
            row = dict(
                goal=self.goal,
                t=t,
                status=status,
                pose=pose,
                error_m=math.dist(pose[:2], self.goal[:2]),
                yaw_error_rad=abs(math.remainder(pose[2] - self.goal[2], math.tau)),
            )
            print("arrived", row, flush=True)
            self.completed.append(row)
            if status != 4 or row["error_m"] > 0.15 or row["yaw_error_rad"] > 0.24:
                raise RuntimeError("Nav2 did not reach the goal")
            self.ready_at = t + 1.0
            self.sent = self.result = None
        if (
            self.sent is None
            and len(self.completed) < len(self.goals)
            and t > self.ready_at
            and self.nav.server_is_ready()
            and self.lifecycle.service_is_ready()
        ):
            if self.probe is None:
                self.probe = self.lifecycle.call_async(GetState.Request())
            elif self.probe.done():
                if self.probe.result().current_state.label == "active":
                    self.goal = self.goals[len(self.completed)]
                    print("goal", t, self.goal, flush=True)
                    request = NavigateToPose.Goal()
                    request.pose.header.frame_id = "map"
                    request.pose.header.stamp = stamp(t)
                    request.pose.pose.position.x, request.pose.pose.position.y = (
                        self.goal[:2]
                    )
                    request.pose.pose.orientation = tf(
                        "map", "target", stamp(t), self.goal
                    ).transform.rotation
                    self.sent = self.nav.send_goal_async(request)
                    self.cmd_at = -10.0
                self.probe = None
        return len(self.completed) == len(self.goals) and t > self.ready_at

    def velocity(self):
        return self.cmd if self.sent and self.t - self.cmd_at < 0.25 else ZERO


def main(root, goals=GOALS):
    guard()
    work = root / "nav"
    rclpy.init()
    front = Frontend(work)
    task = Mission(front, goals)
    try:
        with (
            (work / "sense.in").open("w") as tx,
            (work / "sense.out").open() as rx,
            (work / "track.jsonl").open("w") as log,
        ):
            for i in range(1300):
                cmd = task.velocity()
                print(json.dumps(cmd), file=tx, flush=True)
                if rx.readline().strip() != str(i):
                    raise RuntimeError("Physics sequence mismatch")
                with np.load(work / "raw" / f"{i:04d}.npz") as raw:
                    if i == 0:
                        tracker = Tracker(root, level(raw), front)
                    state = front.ingest(raw)
                if state is None:
                    continue
                t = task.t = state[0]
                pose = tracker.update(state)
                front.spin(0.02)
                done = task.update(t, pose)
                row = dict(
                    t=t,
                    pose=pose,
                    cmd=cmd,
                    goal=task.goal,
                    plan=task.plan,
                    scan_xy=tracker.scan_xy,
                    raw_cmd=task.raw_cmd,
                    smoothed=task.smoothed,
                    final_cmd=task.velocity(),
                    icp=tracker.icp[-1],
                )
                print(json.dumps(row), file=log, flush=True)
                task.plan = None
                if i % 25 == 0:
                    print(
                        round(t, 2),
                        np.round(pose, 3),
                        np.round(cmd, 3),
                        "plans",
                        task.plan_count,
                        flush=True,
                    )
                if done:
                    break
            else:
                raise TimeoutError("Navigation timed out")
            print("null", file=tx, flush=True)
        if not task.plan_count or not task.count:
            raise RuntimeError("Missing Nav2 path or control")
        result = dict(
            goals=task.completed,
            plans=task.plan_count,
            cmd_vel_messages=task.count,
            fastlio_outputs=len(front.rows),
            lidar_scans=front.sent,
            imu_samples=front.sent * 20,
            icp_updates=len(tracker.icp),
            icp_accepted=sum(x[-1] for x in tracker.icp),
        )
        (work / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
    finally:
        front.close()
        rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--goal", type=float, nargs=3, metavar=("X", "Y", "YAW"))
    args = parser.parse_args()
    main(Path("/runlab"), [args.goal] if args.goal else GOALS)
