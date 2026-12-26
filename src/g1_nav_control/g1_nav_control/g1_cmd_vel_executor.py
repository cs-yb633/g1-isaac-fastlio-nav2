"""Receive /cmd_vel and execute it safely on real G1 through explicit safety gates."""

import json
import math
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from .loco_command_sink import DEFAULT_ALLOWED_FSM_IDS, LocoCommandSink
from .velocity_safety import (
    STOPPED,
    VelocityRamp,
    VelocityWatchdog,
    apply_deadband,
    safe_velocity,
)


class G1CmdVelExecutor(Node):
    """Guarded ROS 2 Twist executor with ramping, deadband, watchdog, and E-stop."""

    LOG_INTERVAL_SECONDS = 0.5
    CONTROL_LOOP_SECONDS = 0.05  # 20 Hz deterministic safety/ramp loop
    STATUS_PERIOD_SECONDS = 0.5

    def __init__(self) -> None:
        super().__init__("g1_cmd_vel_executor")

        self.declare_parameter("dry_run", True)
        self.declare_parameter("network_interface", "enp6s0")
        self.declare_parameter("enable_motion", False)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("e_stop_topic", "/g1/e_stop")
        self.declare_parameter("status_topic", "/g1/motion_status")
        self.declare_parameter("max_vx", 0.30)
        self.declare_parameter("max_vy", 0.0)
        self.declare_parameter("max_wz", 0.50)
        self.declare_parameter("deadband_vx", 0.02)
        self.declare_parameter("deadband_vy", 0.02)
        self.declare_parameter("deadband_wz", 0.03)
        self.declare_parameter("max_acc_x", 0.50)
        self.declare_parameter("max_dec_x", 1.00)
        self.declare_parameter("max_acc_y", 0.30)
        self.declare_parameter("max_dec_y", 0.60)
        self.declare_parameter("max_acc_wz", 0.80)
        self.declare_parameter("max_dec_wz", 1.60)
        self.declare_parameter("cmd_timeout", 0.35)
        self.declare_parameter("fsm_check_interval", 0.5)
        self.declare_parameter("allowed_fsm_ids", list(DEFAULT_ALLOWED_FSM_IDS))

        self._dry_run = self.get_parameter("dry_run").value
        self._enable_motion = self.get_parameter("enable_motion").value
        if not isinstance(self._dry_run, bool) or not isinstance(
            self._enable_motion, bool
        ):
            raise ValueError("dry_run and enable_motion must be booleans")

        network_interface = self.get_parameter("network_interface").value
        self._max_vx = float(self.get_parameter("max_vx").value)
        self._max_vy = float(self.get_parameter("max_vy").value)
        self._max_wz = float(self.get_parameter("max_wz").value)
        self._deadband_vx = float(self.get_parameter("deadband_vx").value)
        self._deadband_vy = float(self.get_parameter("deadband_vy").value)
        self._deadband_wz = float(self.get_parameter("deadband_wz").value)
        timeout = float(self.get_parameter("cmd_timeout").value)
        fsm_check_interval = float(self.get_parameter("fsm_check_interval").value)
        allowed_fsm_ids = self.get_parameter("allowed_fsm_ids").value

        # Validate configuration before creating ROS entities.
        safe_velocity(
            0.0,
            0.0,
            0.0,
            max_vx=self._max_vx,
            max_vy=self._max_vy,
            max_wz=self._max_wz,
        )
        apply_deadband(
            STOPPED,
            deadband_vx=self._deadband_vx,
            deadband_vy=self._deadband_vy,
            deadband_wz=self._deadband_wz,
        )
        self._ramp = VelocityRamp(
            max_acc_x=float(self.get_parameter("max_acc_x").value),
            max_dec_x=float(self.get_parameter("max_dec_x").value),
            max_acc_y=float(self.get_parameter("max_acc_y").value),
            max_dec_y=float(self.get_parameter("max_dec_y").value),
            max_acc_wz=float(self.get_parameter("max_acc_wz").value),
            max_dec_wz=float(self.get_parameter("max_dec_wz").value),
        )
        self._watchdog = VelocityWatchdog(timeout)
        clock = self.get_clock()
        self._command_sink = LocoCommandSink(
            dry_run=self._dry_run,
            enable_motion=self._enable_motion,
            network_interface=network_interface,
            command_duration=timeout,
            allowed_fsm_ids=allowed_fsm_ids,
            fsm_check_interval=fsm_check_interval,
            fsm_clock_ns=lambda: clock.now().nanoseconds,
        )
        self._require_localization = self.declare_parameter("require_localization", False).value
        self._health_stamp = 0
        self._health_received = 0
        self._health_ok = False
        self._scan_stamp = 0
        if self._require_localization:
            self._scan_sub = self.create_subscription(LaserScan, "/scan", self._on_scan, 1)
            self._health_sub = self.create_subscription(
                String, "/g1/localization_status", self._on_health, 1
            )
        self._e_stop = False
        self._motion_active = False
        self._last_result = "idle"
        self._last_command_log_time = float("-inf")
        self._last_tick_time = self._now_seconds()

        if self._command_sink.current_fsm_id is not None:
            self.get_logger().info(
                f"Current G1 FSM: {self._command_sink.current_fsm_id} "
                f"(allowed: {list(self._command_sink.allowed_fsm_ids)})"
            )
        if self._dry_run:
            self.get_logger().info("DRY-RUN MODE: Unitree SDK is not initialized")
        elif not self._enable_motion:
            self.get_logger().warning(
                "MOTION DISABLED: velocity commands cannot reach SetVelocity"
            )
        else:
            self.get_logger().warning(
                f"LIVE MOTION ARMED: max_vx={self._max_vx:.2f} "
                f"max_vy={self._max_vy:.2f} max_wz={self._max_wz:.2f} "
                f"timeout={timeout:.2f}s"
            )

        self._status_pub = self.create_publisher(
            String, self.get_parameter("status_topic").value, 10
        )
        self._subscription = self.create_subscription(
            Twist, self.get_parameter("cmd_vel_topic").value, self._on_cmd_vel, 1
        )
        self._estop_sub = self.create_subscription(
            Bool, self.get_parameter("e_stop_topic").value, self._on_e_stop, 10
        )
        self._timer = self.create_timer(
            self.CONTROL_LOOP_SECONDS, self._on_control_tick
        )
        self._last_status = None
        self._last_status_time = float("-inf")
        self._status_timer = self.create_timer(
            self.CONTROL_LOOP_SECONDS, self._publish_status,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def _now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0

    def _format_prefix(self, result: str) -> str:
        if result == "dry_run":
            return "DRY-RUN"
        if result == "motion_disabled":
            return "MOTION DISABLED"
        if result == "fsm_rejected":
            return f"FSM {self._command_sink.current_fsm_id} REJECTED"
        if result == "error":
            return "SDK ERROR"
        if result == "stopped":
            return "COMMAND STOP"
        return "COMMAND SENT"

    def _safe_stop_robot(self, reason: str) -> None:
        self._watchdog.force_stop()
        self._ramp.reset()
        try:
            result = self._command_sink.stop()
        except Exception as error:  # noqa: BLE001
            self._last_result = "error"
            self.get_logger().error(
                f"Failed to send stop during {reason}: {error}",
                throttle_duration_sec=1.0,
            )
            return
        self._last_result = result
        self._motion_active = False
        self.get_logger().warning(f"{self._format_prefix(result)} ({reason})")

    def _on_e_stop(self, msg: Bool) -> None:
        if msg.data and not self._e_stop:
            self._e_stop = True
            self._safe_stop_robot("E-STOP ENGAGED")
        elif not msg.data and self._e_stop:
            if not self._dry_run:
                self._command_sink.invalidate_fsm()
            self._e_stop = False
            self.get_logger().warning("E-STOP CLEARED: awaiting new /cmd_vel")

    def _on_scan(self, msg: LaserScan) -> None:
        # Humble Collision Monitor ignores expired sources and can pass velocity through.
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if (msg.header.frame_id != "base_footprint" or stamp <= self._scan_stamp
                or len(msg.ranges) * msg.angle_increment < 2 * math.pi - 0.02
                or not any(math.isfinite(r) and msg.range_min <= r <= msg.range_max
                           for r in msg.ranges)):
            self._scan_stamp = 0
        else:
            self._scan_stamp = stamp
        self._check_localization()

    def _on_health(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            stamp = data["stamp_ns"]
            self._health_ok = (
                type(stamp) is int and stamp > self._health_stamp
                and data["state"] in ("TRACKING", "DEGRADED")
                and data["localized"] is True and data["tf_valid"] is True
            )
            if type(stamp) is int and self._health_stamp < stamp <= self.get_clock().now().nanoseconds:
                self._health_stamp = stamp
            else:
                self._health_ok = False
        except (ValueError, KeyError, TypeError):
            self._health_ok = False
        self._health_received = time.monotonic_ns()
        self._check_localization()

    def _check_localization(self) -> bool:
        if not self._require_localization:
            return True
        now = self.get_clock().now().nanoseconds
        if (self._health_ok and self._scan_stamp > 0
                and 0 <= now - self._scan_stamp <= 350_000_000
                and 0 <= now - self._health_stamp <= 350_000_000
                and time.monotonic_ns() - self._health_received <= 350_000_000):
            return True
        self._health_ok = False
        if self._motion_active or not self._watchdog.desired.is_zero or not self._ramp.current.is_zero:
            self._safe_stop_robot("localization or collision scan unavailable")
        return False

    def _on_cmd_vel(self, msg: Twist) -> None:
        if not self._check_localization():
            return
        velocity = safe_velocity(
            msg.linear.x,
            msg.linear.y,
            msg.angular.z,
            max_vx=self._max_vx,
            max_vy=self._max_vy,
            max_wz=self._max_wz,
        )
        if velocity is None:
            self.get_logger().warning("Rejected /cmd_vel containing NaN or Inf")
            return
        if self._e_stop:
            self.get_logger().warning(
                "E-STOP active: ignoring /cmd_vel", throttle_duration_sec=2.0
            )
            return

        velocity = apply_deadband(
            velocity,
            deadband_vx=self._deadband_vx,
            deadband_vy=self._deadband_vy,
            deadband_wz=self._deadband_wz,
        )
        now = self._now_seconds()
        if self._require_localization and velocity.is_zero:
            # A Collision Monitor stop must not coast through the deceleration ramp.
            if self._motion_active or not self._watchdog.desired.is_zero:
                self._safe_stop_robot("navigation zero command")
            return
        self._watchdog.accept(velocity, now)

    def _on_control_tick(self) -> None:
        now = self._now_seconds()
        dt = max(0.0, min(now - self._last_tick_time, 0.25))
        self._last_tick_time = now

        if self._e_stop or not self._check_localization():
            return

        if self._watchdog.check(now):
            if self._motion_active or not self._ramp.current.is_zero:
                self._safe_stop_robot("watchdog STOP")
            return

        desired = self._watchdog.desired
        if desired.is_zero and not self._motion_active and self._ramp.current.is_zero:
            return

        ramped = self._ramp.step(desired, dt)
        try:
            if ramped.is_zero and desired.is_zero:
                result = self._command_sink.stop()
                self._motion_active = False
            else:
                result = self._command_sink.apply(ramped)
                if result == "fsm_rejected":
                    self._safe_stop_robot("FSM unavailable or not walking")
                    return
                self._motion_active = True
        except Exception as error:  # noqa: BLE001
            self._last_result = "error"
            self._ramp.reset()
            self._motion_active = False
            self.get_logger().error(
                f"Unitree SDK velocity error: {error}",
                throttle_duration_sec=1.0,
            )
            return

        self._last_result = result
        if now - self._last_command_log_time >= self.LOG_INTERVAL_SECONDS:
            self.get_logger().info(
                f"{self._format_prefix(result)} "
                f"vx={ramped.vx:.3f} vy={ramped.vy:.3f} wz={ramped.wz:.3f}"
            )
            self._last_command_log_time = now

    def _publish_status(self) -> None:
        sample = self._command_sink.fsm_sample()
        now = time.monotonic()
        status = (sample.stamp_ns, self._e_stop, self._last_result == "error")
        if status == self._last_status and now - self._last_status_time < self.STATUS_PERIOD_SECONDS:
            return
        self._last_status, self._last_status_time = status, now
        payload = {
            "dry_run": self._dry_run,
            "enable_motion": self._enable_motion,
            "e_stop": self._e_stop,
            "fsm_id": sample.fsm_id,
            "fsm_valid": sample.fsm_id is not None,
            "fsm_stamp_ns": sample.stamp_ns,
            "allowed_fsm_ids": list(self._command_sink.allowed_fsm_ids),
            "last_result": self._last_result,
            "vx": round(self._ramp.current.vx, 4),
            "vy": round(self._ramp.current.vy, 4),
            "wz": round(self._ramp.current.wz, 4),
        }
        msg = String()
        msg.data = json.dumps(payload, sort_keys=True)
        self._status_pub.publish(msg)

    def destroy_node(self):
        if not self._dry_run:
            self._command_sink.close()
        return super().destroy_node()

    def shutdown_stop(self) -> None:
        self._safe_stop_robot("executor shutdown")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = G1CmdVelExecutor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.shutdown_stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
