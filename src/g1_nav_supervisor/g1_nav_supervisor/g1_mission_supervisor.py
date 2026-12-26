"""ROS adapter for the G1 safety policy. Never sends a goal or a velocity."""

from dataclasses import asdict, replace
import json
import time

from action_msgs.msg import GoalStatusArray
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .cancel_client import CancelClient
from .heartbeats import Heartbeat, valid_odom, valid_scan
from .supervisor_fsm import Snapshot, State, SupervisorFSM, parse_localization, parse_motion


class G1MissionSupervisor(Node):
    def __init__(self):
        super().__init__("g1_mission_supervisor")
        self._fsm = SupervisorFSM(
            heartbeat_timeout_sec=self.declare_parameter("heartbeat_timeout_sec", 0.30).value,
            motion_timeout_sec=self.declare_parameter("motion_timeout_sec", 1.15).value,
            heartbeat_grace_sec=self.declare_parameter("heartbeat_grace_sec", 0.05).value,
            max_degraded_sec=self.declare_parameter("max_degraded_sec", 1.0).value,
        )
        self._cancel = CancelClient(self)
        self._loc = self._motion = None
        self._stop = False
        self._fsm_after_ns = 0
        self._last_stop = None
        self._counts = dict(transitions=0, resets=0, reset_denied=0, soft_stops=0)
        self._beats = {name: Heartbeat() for name in
                       ("localization", "motion", "fsm", "scan", "odom", "nav_status", "e_stop")}
        self._health_pub = self.create_publisher(String, "/g1/system_health", 10)
        self._stop_pub = self.create_publisher(Bool, "/g1/e_stop", 10)
        self.create_subscription(String, "/g1/localization_status", self._on_loc, 10)
        self.create_subscription(String, "/g1/motion_status", self._on_motion, 10)
        self.create_subscription(Bool, "/g1/e_stop", self._on_stop, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status",
                                 self._on_status, qos_profile_action_status_default)
        self.create_service(Trigger, "/g1/supervisor/reset", self._reset)
        self.create_service(Trigger, "/g1/supervisor/cancel_all", self._cancel_all)
        # Watchdogs and retries must run even if /clock freezes.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.02, self._evaluate, clock=steady)
        self.create_timer(0.20, lambda: self._evaluate(publish=True), clock=steady)

    def _record(self, name, stamp_ns=None):
        if name in ("scan", "odom", "localization", "motion"):
            # A late frame arriving between timer ticks cannot repair an expired lease.
            self._evaluate()
        return self._beats[name].observe(
            time.monotonic_ns(), self.get_clock().now().nanoseconds, stamp_ns
        )

    def _on_loc(self, msg):
        try:
            loc = parse_localization(msg.data)
            self._loc = loc if self._record("localization", loc.stamp_ns) else None
        except (ValueError, RecursionError):
            self._loc = None
        self._evaluate()

    def _on_motion(self, msg):
        self._record("motion")
        try:
            motion = parse_motion(msg.data)
            if motion.e_stop and not (self._motion and self._motion.e_stop):
                self._stop = True
            if motion.fsm_valid and not self._record("fsm", motion.fsm_stamp_ns):
                motion = replace(motion, fsm_valid=False)
            self._motion = motion
        except (ValueError, RecursionError):
            self._motion = None
        self._evaluate()

    def _on_stop(self, msg):
        self._record("e_stop")
        if self._stop and not msg.data:
            # A pre-stop executor report cannot confirm the operator's clear.
            self._motion = None
            self._fsm_after_ns = self.get_clock().now().nanoseconds
            self._last_stop = None
        self._stop = msg.data
        self._evaluate()

    def _on_status(self, msg):
        self._record("nav_status")
        self._cancel.observe(msg)
        self._evaluate()

    def _on_scan(self, msg):
        if valid_scan(msg):
            self._record("scan", _stamp(msg))

    def _on_odom(self, msg):
        if valid_odom(msg):
            self._record("odom", _stamp(msg))

    def _send_stop(self, now):
        self._stop = True
        self._last_stop = now
        self._counts["soft_stops"] += 1
        self._stop_pub.publish(Bool(data=True))

    def _cancel_all(self, request, response):
        self._cancel.request()
        self._send_stop(time.monotonic_ns())
        self._evaluate()
        response.success = True
        response.message = "Soft E-stop asserted, cancel-all scheduled. Check /g1/system_health."
        return response

    def _reset(self, request, response):
        decision = self._evaluate(reset=True)
        response.success = decision.state == State.READY
        response.message = ("READY" if response.success else "Reset refused: " +
                            (", ".join(decision.fault_reasons) or decision.state.value))
        return response

    def _evaluate(self, *, reset=False, publish=False):
        now, ros_ns = time.monotonic_ns(), self.get_clock().now().nanoseconds
        ages = {key: beat.age(now, ros_ns) for key, beat in self._beats.items()}
        snapshot = Snapshot(
            localization=self._loc, motion=self._motion, e_stop=self._stop,
            localization_age_ns=ages["localization"], motion_age_ns=ages["motion"],
            scan_age_ns=ages["scan"], odom_age_ns=ages["odom"],
            fsm_age_ns=ages["fsm"], fsm_after_ns=self._fsm_after_ns,
            goal_active=self._cancel.goal_active, cancel_pending=self._cancel.pending,
            cancel_overdue=self._cancel.overdue(now),
        )
        previous = self._fsm.state
        decision = self._fsm.update(now, snapshot, reset=reset)
        self._cancel.tick(now, decision.cancel_nav_goal)
        if (decision.engage_soft_estop and not (self._motion and self._motion.e_stop)
                and (self._last_stop is None or now - self._last_stop >= 500_000_000)):
            self._send_stop(now)
        if reset:
            self._counts["resets" if decision.state == State.READY else "reset_denied"] += 1
        if previous != decision.state:
            self._counts["transitions"] += 1
            self.get_logger().info(f"{previous.value} -> {decision.state.value} "
                                   f"{decision.fault_reasons}")
            publish = True
        if publish:
            report = dict(
                **asdict(decision), stamp_ns=ros_ns, age_ns=ages,
                localization=asdict(self._loc) if self._loc else None,
                motion=asdict(self._motion) if self._motion else None,
                e_stop=self._stop, goal_active=self._cancel.goal_active,
                cancel_pending=self._cancel.pending, cancel_error=self._cancel.last_error,
                counters=dict(**self._counts, cancel_requests=self._cancel.requests,
                              cancel_accepted=self._cancel.accepted,
                              cancel_failures=self._cancel.failures),
            )
            self._health_pub.publish(String(data=json.dumps(report)))
        return decision


def _stamp(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = G1MissionSupervisor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
