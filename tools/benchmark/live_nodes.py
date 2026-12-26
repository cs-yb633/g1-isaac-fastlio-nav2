"""Compose the six production nodes in a process separate from the DDS injector."""

import json
import os
from pathlib import Path
import select
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.time import Time
from std_msgs.msg import String

from g1_nav_adapter.g1_odom_tf_node import G1OdomTfNode
from g1_nav_adapter.g1_scan_filter import G1ScanFilterNode
from g1_nav_control.g1_cmd_vel_executor import G1CmdVelExecutor
from g1_nav_localization.g1_3d_localizer import G13DLocalizerNode
from g1_nav_localization.g1_fastlio_odom_bridge import G1FastLioOdomBridgeNode
from g1_nav_localization.g1_pointcloud_ground_filter import G1PointCloudGroundFilterNode

from .replay import CONFIG, gate


class ObservedLocalizer(G13DLocalizerNode):
    """Link the periodic status stamp to the exact sensor stamp once per accepted fit."""

    def __init__(self, emit):
        super().__init__()
        self.emit = emit
        self.recorded = 0

    def _publish_status(self, payload):
        super()._publish_status(payload)
        if payload["state"] == "TRACKING" and self._health.success > self.recorded:
            self.recorded = self._health.success
            self.emit("fit", payload["stamp_ns"], self.recorded)


class ObservedSink:
    """Pass through to the original dry-run sink. The normal status topic is only 2 Hz."""

    def __init__(self, sink, owner):
        if not sink.dry_run or sink.enable_motion:
            raise RuntimeError("Benchmark requires a disarmed dry-run executor")
        self.sink = sink
        self.owner = owner
        self.moving = False

    def __getattr__(self, name):
        return getattr(self.sink, name)

    def apply(self, velocity):
        result = self.sink.apply(velocity)
        self.moving = not velocity.is_zero
        self.owner.emit("output", time.monotonic(), (velocity.vx, velocity.vy, velocity.wz),
                        self.owner.reason())
        return result

    def stop(self):
        result = self.sink.stop()
        self.moving = False
        self.owner.emit("output", time.monotonic(), (0., 0., 0.), self.owner.stop_cause)
        return result


class ObservedExecutor(G1CmdVelExecutor):
    """Observe DDS callback boundaries without driving any callback manually."""

    def __init__(self, emit):
        super().__init__()
        self.emit = emit
        self.state = "UNINITIALIZED"
        self.scan_time = 0
        self.engaged = False
        self.stop_cause = None
        self._command_sink = ObservedSink(self._command_sink, self)

    def reason(self):
        return gate(self.state, self.get_clock().now().nanoseconds - self.scan_time, self.engaged)

    def _on_health(self, msg):
        self.state = json.loads(msg.data)["state"]
        super()._on_health(msg)

    def _on_scan(self, msg):
        self.scan_time = Time.from_msg(msg.header.stamp).nanoseconds
        super()._on_scan(msg)

    def _on_e_stop(self, msg):
        self.engaged = msg.data
        super()._on_e_stop(msg)

    def _safe_stop_robot(self, reason):
        # Authenticate the stop source so a coincident localization failure
        # cannot masquerade as a successful watchdog or E-stop.
        self.stop_cause = {
            "watchdog STOP": "watchdog",
            "E-STOP ENGAGED": "estop",
            "localization or collision scan unavailable": self.reason(),
        }.get(reason, reason)
        try:
            super()._safe_stop_robot(reason)
        finally:
            self.stop_cause = None

    def _on_cmd_vel(self, msg):
        received = time.monotonic()
        reason = self.reason()
        super()._on_cmd_vel(msg)
        if reason:
            # A rejected command can itself cause the stop. Sample after the callback.
            received = time.monotonic()
            if (self._command_sink.moving or not self._ramp.current.is_zero
                    or not self._watchdog.desired.is_zero):
                self.emit("held")
        self.emit("command", received, (msg.linear.x, msg.linear.y, msg.angular.z), reason)

    def _on_control_tick(self):
        reason = self.reason()
        super()._on_control_tick()
        if reason and (self._command_sink.moving or not self._ramp.current.is_zero):
            self.emit("held")


def main(pcd):
    if os.getenv("ROS_DOMAIN_ID") != "84" or os.getenv("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("The node process must be isolated on localhost domain 84")
    # Both odometry nodes use odom -> base_footprint. Give the dog path its own
    # output topics so the ICP listener can only consume FAST-LIO transforms.
    rclpy.init(args=[
        "--ros-args", "--log-level", "warn",
        "--params-file", str(CONFIG / "fast_lio_mid360.yaml"),
        "--params-file", str(CONFIG / "g1_scan_filter.yaml"),
        "-r", "g1_odom_tf_node:/tf:=/benchmark/dog_tf",
        "-p", "g1_odom_tf_node:planar_odom_topic:=/benchmark/dog_odom",
        "-p", f"g1_3d_localizer:pcd_path:={pcd}",
        "-p", "g1_3d_localizer:update_rate_hz:=20.0",
        "-p", "g1_cmd_vel_executor:dry_run:=true",
        "-p", "g1_cmd_vel_executor:enable_motion:=false",
        "-p", "g1_cmd_vel_executor:require_localization:=true",
        "-p", "g1_cmd_vel_executor:max_vy:=0.20",
    ])
    observer = rclpy.create_node("benchmark_observer")
    events = observer.create_publisher(String, "/benchmark/events", 256)

    def emit(*event):
        events.publish(String(data=json.dumps(event)))

    executor = SingleThreadedExecutor()
    control = ObservedExecutor(emit)
    nodes = [observer, G1OdomTfNode(), G1ScanFilterNode(), G1FastLioOdomBridgeNode(),
             G1PointCloudGroundFilterNode(), ObservedLocalizer(emit), control]
    for node in nodes:
        executor.add_node(node)
    try:
        # The driver owns the write end. EOF requests a clean shutdown between
        # callbacks, including when the driver itself exits unexpectedly.
        while rclpy.ok() and not select.select([sys.stdin], [], [], 0)[0]:
            executor.spin_once(timeout_sec=0.05)
        if rclpy.ok():
            control.shutdown_stop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(Path(sys.argv[1]))
