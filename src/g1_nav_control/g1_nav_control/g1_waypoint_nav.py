"""CLI tool for G1 point-to-point navigation, waypoint saving, patrol, and initial pose."""

import argparse
import json
import math
from pathlib import Path
import sys
import time
from typing import Optional

from .waypoint_store import (
    Waypoint,
    load_waypoints,
    quaternion_to_yaw,
    save_waypoints,
    yaw_to_quaternion,
)

DEFAULT_WAYPOINT_FILE = "waypoints/default.yaml"


def _build_pose_stamped(waypoint: Waypoint, stamp):
    from geometry_msgs.msg import PoseStamped

    qx, qy, qz, qw = yaw_to_quaternion(waypoint.yaw)
    pose = PoseStamped()
    pose.header.frame_id = waypoint.frame_id
    pose.header.stamp = stamp
    pose.pose.position.x = waypoint.x
    pose.pose.position.y = waypoint.y
    pose.pose.position.z = 0.0
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


def _lookup_robot_pose(frame_id: str, base_frame: str, timeout_sec: float) -> Waypoint:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.time import Time
    import tf2_ros

    rclpy.init()
    node = Node("g1_waypoint_tf_lookup")
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)
    deadline = time.monotonic() + timeout_sec
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if buffer.can_transform(frame_id, base_frame, Time(), Duration(seconds=0.1)):
                tf_msg = buffer.lookup_transform(frame_id, base_frame, Time())
                t = tf_msg.transform.translation
                q = tf_msg.transform.rotation
                yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
                return Waypoint(name="live", x=t.x, y=t.y, yaw=yaw, frame_id=frame_id)
        raise RuntimeError(
            f"Timed out waiting for TF {frame_id} -> {base_frame}. "
            "Ensure mapping or localization is running."
        )
    finally:
        del listener
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _publish_initial_pose(waypoint: Waypoint, publish_count: int = 5) -> None:
    from geometry_msgs.msg import PoseWithCovarianceStamped
    import rclpy
    from rclpy.node import Node

    qx, qy, qz, qw = yaw_to_quaternion(waypoint.yaw)
    rclpy.init()
    node = Node("g1_initial_pose_pub")
    pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    try:
        time.sleep(0.3)
        for _ in range(publish_count):
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = waypoint.frame_id
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.pose.position.x = waypoint.x
            msg.pose.pose.position.y = waypoint.y
            msg.pose.pose.position.z = 0.0
            msg.pose.pose.orientation.x = qx
            msg.pose.pose.orientation.y = qy
            msg.pose.pose.orientation.z = qz
            msg.pose.pose.orientation.w = qw
            msg.pose.covariance = [
                0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.07,
            ]
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _navigate_waypoints(
    targets,
    *,
    action_name: str = "/navigate_to_pose",
    server_timeout_sec: float = 10.0,
    goal_timeout_sec: float = 180.0,
    wait_sec: float = 0.0,
    loop: bool = False,
) -> int:
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node

    rclpy.init()
    node = Node("g1_waypoint_navigator")
    client = ActionClient(node, NavigateToPose, action_name)
    goal_handle = None
    last_log = [0.0]

    def on_feedback(feedback_msg):
        now = time.monotonic()
        if now - last_log[0] >= 1.0:
            dist = feedback_msg.feedback.distance_remaining
            print(f"  -> distance remaining: {dist:.2f} m", flush=True)
            last_log[0] = now

    try:
        print(f"Waiting for Nav2 action server {action_name}...", flush=True)
        if not client.wait_for_server(timeout_sec=server_timeout_sec):
            print(f"ERROR: Nav2 action server {action_name} not available", file=sys.stderr)
            return 2

        cycle = 0
        while True:
            cycle += 1
            for target in targets:
                print(
                    f"[cycle {cycle}] Navigating to '{target.name}' "
                    f"(x={target.x:.3f}, y={target.y:.3f}, yaw={target.yaw:.3f} rad)",
                    flush=True,
                )
                goal = NavigateToPose.Goal()
                goal.pose = _build_pose_stamped(target, node.get_clock().now().to_msg())
                send_future = client.send_goal_async(goal, feedback_callback=on_feedback)
                rclpy.spin_until_future_complete(node, send_future, timeout_sec=10.0)
                goal_handle = send_future.result()
                if goal_handle is None or not goal_handle.accepted:
                    print(f"ERROR: Goal '{target.name}' rejected by Nav2", file=sys.stderr)
                    return 1

                result_future = goal_handle.get_result_async()
                deadline = time.monotonic() + goal_timeout_sec
                while rclpy.ok() and not result_future.done():
                    rclpy.spin_once(node, timeout_sec=0.1)
                    if time.monotonic() > deadline:
                        print(f"ERROR: Goal '{target.name}' timed out; canceling", file=sys.stderr)
                        cancel_future = goal_handle.cancel_goal_async()
                        rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=3.0)
                        return 1

                status = result_future.result().status
                goal_handle = None
                if status != GoalStatus.STATUS_SUCCEEDED:
                    print(
                        f"ERROR: Goal '{target.name}' ended with status={status}",
                        file=sys.stderr,
                    )
                    return 1
                print(f"Arrived at '{target.name}'!", flush=True)
                if wait_sec > 0.0:
                    time.sleep(wait_sec)
            if not loop:
                break
        return 0
    except KeyboardInterrupt:
        print("\nInterrupted! Canceling active Nav2 goal...", file=sys.stderr)
        if goal_handle is not None:
            try:
                cancel_future = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=3.0)
            except Exception:  # noqa: BLE001
                pass
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _resolve_target(
    name: Optional[str],
    x: Optional[float],
    y: Optional[float],
    yaw: Optional[float],
    frame_id: str,
    waypoint_file: Path,
) -> Waypoint:
    if name is not None:
        waypoints = load_waypoints(waypoint_file)
        if name not in waypoints:
            raise ValueError(
                f"Waypoint '{name}' not found in {waypoint_file}. "
                f"Available: {sorted(waypoints.keys())}"
            )
        return waypoints[name]
    if x is None or y is None:
        raise ValueError("Specify either a waypoint name or both --x and --y")
    return Waypoint(
        name="custom",
        x=float(x),
        y=float(y),
        yaw=float(0.0 if yaw is None else yaw),
        frame_id=frame_id,
    )


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Unitree G1 point-to-point & named waypoint navigation CLI."
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_save = sub.add_parser("save", help="Save current map->base_footprint pose as a named waypoint")
    p_save.add_argument("name")
    p_save.add_argument("--file", default=DEFAULT_WAYPOINT_FILE)
    p_save.add_argument("--frame-id", default="map")
    p_save.add_argument("--base-frame", default="base_footprint")
    p_save.add_argument("--timeout-sec", type=float, default=5.0)
    p_save.add_argument("--x", type=float, default=None, help="Manual x override (skips TF lookup)")
    p_save.add_argument("--y", type=float, default=None, help="Manual y override (skips TF lookup)")
    p_save.add_argument("--yaw", type=float, default=0.0, help="Manual yaw in rad")

    p_list = sub.add_parser("list", help="List saved waypoints")
    p_list.add_argument("--file", default=DEFAULT_WAYPOINT_FILE)

    p_del = sub.add_parser("delete", help="Delete a saved waypoint")
    p_del.add_argument("name")
    p_del.add_argument("--file", default=DEFAULT_WAYPOINT_FILE)

    p_init = sub.add_parser("set-initial", help="Publish /initialpose for AMCL / SLAM localization")
    p_init.add_argument("name", nargs="?", default=None)
    p_init.add_argument("--x", type=float, default=None)
    p_init.add_argument("--y", type=float, default=None)
    p_init.add_argument("--yaw", type=float, default=None)
    p_init.add_argument("--frame-id", default="map")
    p_init.add_argument("--file", default=DEFAULT_WAYPOINT_FILE)

    p_goto = sub.add_parser("goto", help="Navigate G1 to a named waypoint or (x, y, yaw)")
    p_goto.add_argument("name", nargs="?", default=None)
    p_goto.add_argument("--x", type=float, default=None)
    p_goto.add_argument("--y", type=float, default=None)
    p_goto.add_argument("--yaw", type=float, default=None)
    p_goto.add_argument("--frame-id", default="map")
    p_goto.add_argument("--file", default=DEFAULT_WAYPOINT_FILE)
    p_goto.add_argument("--timeout-sec", type=float, default=180.0)

    p_patrol = sub.add_parser("patrol", help="Navigate through a sequence of named waypoints")
    p_patrol.add_argument("names", nargs="+")
    p_patrol.add_argument("--file", default=DEFAULT_WAYPOINT_FILE)
    p_patrol.add_argument("--wait-sec", type=float, default=2.0)
    p_patrol.add_argument("--loop", action="store_true")
    p_patrol.add_argument("--timeout-sec", type=float, default=180.0)

    return parser


def main(args=None) -> int:
    parser = _parser()
    opts = parser.parse_args(args)

    try:
        if opts.command == "list":
            waypoints = load_waypoints(Path(opts.file))
            print(
                json.dumps(
                    {
                        name: {
                            "frame_id": wp.frame_id,
                            "x": wp.x,
                            "y": wp.y,
                            "yaw_rad": wp.yaw,
                            "yaw_deg": round(math.degrees(wp.yaw), 2),
                        }
                        for name, wp in sorted(waypoints.items())
                    },
                    indent=2,
                )
            )
            return 0

        if opts.command == "delete":
            path = Path(opts.file)
            waypoints = load_waypoints(path)
            if opts.name not in waypoints:
                raise ValueError(f"Waypoint '{opts.name}' not found in {path}")
            del waypoints[opts.name]
            save_waypoints(path, waypoints)
            print(f"Deleted waypoint '{opts.name}' from {path}")
            return 0

        if opts.command == "save":
            path = Path(opts.file)
            if opts.x is not None and opts.y is not None:
                wp = Waypoint(opts.name, opts.x, opts.y, opts.yaw, opts.frame_id)
            else:
                live = _lookup_robot_pose(opts.frame_id, opts.base_frame, opts.timeout_sec)
                wp = Waypoint(opts.name, live.x, live.y, live.yaw, live.frame_id)
            waypoints = load_waypoints(path)
            waypoints[opts.name] = wp
            save_waypoints(path, waypoints)
            print(
                f"Saved waypoint '{wp.name}' to {path}: "
                f"x={wp.x:.4f}, y={wp.y:.4f}, yaw={wp.yaw:.4f} rad"
            )
            return 0

        if opts.command == "set-initial":
            target = _resolve_target(
                opts.name, opts.x, opts.y, opts.yaw, opts.frame_id, Path(opts.file)
            )
            _publish_initial_pose(target)
            print(
                f"Published /initialpose: x={target.x:.4f}, y={target.y:.4f}, "
                f"yaw={target.yaw:.4f} rad ({target.frame_id})"
            )
            return 0

        if opts.command == "goto":
            target = _resolve_target(
                opts.name, opts.x, opts.y, opts.yaw, opts.frame_id, Path(opts.file)
            )
            return _navigate_waypoints([target], goal_timeout_sec=opts.timeout_sec)

        if opts.command == "patrol":
            waypoints = load_waypoints(Path(opts.file))
            targets = []
            for name in opts.names:
                if name not in waypoints:
                    raise ValueError(
                        f"Waypoint '{name}' not found in {opts.file}. "
                        f"Available: {sorted(waypoints.keys())}"
                    )
                targets.append(waypoints[name])
            return _navigate_waypoints(
                targets,
                goal_timeout_sec=opts.timeout_sec,
                wait_sec=opts.wait_sec,
                loop=opts.loop,
            )
    except Exception as error:  # noqa: BLE001
        print(f"ERROR: {error}", file=sys.stderr)
        return 2
    return 0
