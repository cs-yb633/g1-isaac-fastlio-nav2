"""Exercise the public ROS interfaces, including the actual CancelGoal wire request."""

import json
from time import monotonic
from uuid import uuid4

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from g1_nav_supervisor.g1_mission_supervisor import G1MissionSupervisor


STATUS = "/navigate_to_pose/_action/status"
CANCEL = "/navigate_to_pose/_action/cancel_goal"
RESET = "/g1/supervisor/reset"
STOP = "/g1/supervisor/cancel_all"


class RobotAndNav2(Node):
    def __init__(self):
        super().__init__("mock_robot_and_nav2")
        self.fault = None
        self.cached_stamp = None
        self.reject_first = False
        self.delay_terminal = False
        self.requests = []
        self.estops = []
        self.health = {}
        self.scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.odom = self.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        self.loc = self.create_publisher(String, "/g1/localization_status", 10)
        self.motion = self.create_publisher(String, "/g1/motion_status", 10)
        self.estop = self.create_publisher(Bool, "/g1/e_stop", 10)
        self.status = self.create_publisher(
            GoalStatusArray, STATUS, qos_profile_action_status_default
        )
        self.create_subscription(String, "/g1/system_health", self._health, 10)
        self.create_subscription(Bool, "/g1/e_stop", lambda m: self.estops.append(m.data), 10)
        self.create_service(CancelGoal, CANCEL, self._cancel)
        self.reset = self.create_client(Trigger, RESET)
        self.stop = self.create_client(Trigger, STOP)
        self.create_timer(0.025, self._stream)

    def _health(self, msg):
        self.health = json.loads(msg.data)
        self.health_at = monotonic()

    def _stream(self):
        self.sampled_at = monotonic()
        now = self.get_clock().now()
        if self.fault != "scan":
            scan = LaserScan(angle_increment=0.01, range_min=0.2, range_max=20., ranges=[2.] * 629)
            scan.header.frame_id = "base_footprint"
            scan.header.stamp = now.to_msg()
            self.scan.publish(scan)
        if self.fault != "odom":
            odom = Odometry(child_frame_id="base_footprint")
            odom.header.frame_id = "odom"
            odom.header.stamp = now.to_msg()
            self.odom.publish(odom)
        if self.fault != "localization":
            lost = self.fault == "LOST"
            self.loc.publish(String(data=json.dumps(dict(
                stamp_ns=now.nanoseconds, state="LOST" if lost else "TRACKING",
                localized=not lost, tf_valid=True, reject_reason="icp_timeout" if lost else "",
            ))))
        self.motion.publish(String(data=json.dumps(dict(
            e_stop=self.fault == "motion_estop", fsm_id=0 if self.fault == "fsm" else 500,
            last_result="sent", fsm_valid=True, fsm_stamp_ns=self.cached_stamp or now.nanoseconds,
        ))))

    def start_goal(self):
        self.goal = GoalStatus(status=GoalStatus.STATUS_EXECUTING)
        self.goal.goal_info.goal_id.uuid = list(uuid4().bytes)
        self.goal.goal_info.stamp = self.get_clock().now().to_msg()
        self.status.publish(GoalStatusArray(status_list=[self.goal]))

    def _cancel(self, request, response):
        self.requests.append(monotonic())
        # The zero UUID and zero timestamp together select ALL active goals.
        assert request == CancelGoal.Request()
        if self.reject_first and len(self.requests) == 1:
            response.return_code = CancelGoal.Response.ERROR_REJECTED
        else:
            response.return_code = CancelGoal.Response.ERROR_NONE
            response.goals_canceling = [self.goal.goal_info]
            self.goal.status = (GoalStatus.STATUS_CANCELING if self.delay_terminal
                                else GoalStatus.STATUS_CANCELED)
            self.status.publish(GoalStatusArray(status_list=[self.goal]))
        return response

    def wait(self, condition, timeout=2.0):
        deadline = monotonic() + timeout
        while not condition():
            assert monotonic() < deadline, (self.health, self.requests)
            self.executor.spin_once(timeout_sec=0.01)

    def trigger(self, client):
        future = client.call_async(Trigger.Request())
        self.wait(future.done)
        return future.result()


@pytest.fixture
def robot():
    # Remap both endpoints of every interface, including hidden action names.
    # Never publish test E-stops or cancel requests to the normal robot names.
    prefix = "/test_" + uuid4().hex
    args = ["--ros-args"]
    for name in (STATUS, CANCEL, RESET, STOP, "/scan", "/odom", "/g1/e_stop",
                 "/g1/localization_status", "/g1/motion_status", "/g1/system_health"):
        args.extend(["-r", f"{name}:={prefix}{name}"])
    rclpy.init(args=args, domain_id=83)
    executor = SingleThreadedExecutor()
    try:
        peer = RobotAndNav2()
        executor.add_node(peer)
        executor.add_node(G1MissionSupervisor())
        peer.wait(lambda: peer.status.get_subscription_count() and peer.reset.service_is_ready()
                  and peer.stop.service_is_ready())
        peer.status.publish(GoalStatusArray())
        peer.wait(lambda: peer.health.get("state") == "READY")
        assert peer.health["allow_new_goals"]
        peer.start_goal()
        peer.wait(lambda: peer.health["state"] == "NAVIGATING")
        assert not peer.requests
        yield peer
    finally:
        for node in executor.get_nodes():
            node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


@pytest.mark.parametrize("fault", [
    "LOST", "scan", "odom", "localization", "fsm", "estop", "motion_estop",
])
def test_cancel_latency_and_reset_gate(robot, fault):
    state = "ESTOP_LATCHED" if "estop" in fault else "FAULT_CANCELLED"
    # For a heartbeat loss, charge the complete interval since the last sample.
    silent = fault in ("scan", "odom", "localization")
    start = robot.sampled_at if silent else monotonic()
    robot.fault = fault
    if fault == "estop":
        # The next executor heartbeat still says false. It cannot clear this signal.
        robot.estop.publish(Bool(data=True))
    robot.wait(lambda: robot.requests and robot.health["state"] == state)
    latency = robot.requests[0] - start
    print(f"{fault}: CancelGoal in {latency:.3f}s, {state} in {robot.health_at - start:.3f}s")
    assert latency < 0.5
    if silent:
        assert latency >= 0.34  # Default 350 ms lease, with scheduling tolerance.
    assert robot.health_at - start < 0.5
    assert robot.health["fault_reasons"]
    assert robot.health["operator_reset_required"]
    assert not robot.health["allow_new_goals"]
    denied = robot.trigger(robot.reset)
    assert not denied.success and denied.message

    robot.fault = None
    if "estop" in fault:
        robot.estop.publish(Bool(data=False))
    # Require live, recovered inputs and continued latching across multiple ticks.
    recovered = monotonic()
    robot.wait(lambda: robot.health_at > recovered + 0.4)
    assert robot.health["state"] == state
    assert len(robot.requests) == 1
    assert robot.trigger(robot.reset).success
    robot.wait(lambda: robot.health["state"] == "READY")
    assert not robot.health["operator_reset_required"]


def test_cancel_all_stops_and_retries_then_cancels_a_new_goal(robot):
    robot.reject_first = True
    assert robot.trigger(robot.stop).success
    robot.wait(lambda: True in robot.estops and len(robot.requests) >= 2
               and robot.health["state"] == "ESTOP_LATCHED")
    assert robot.requests[1] - robot.requests[0] >= 0.1
    robot.wait(lambda: robot.health_at > robot.requests[1] + 0.4)
    assert len(robot.requests) == 2
    assert not robot.trigger(robot.reset).success

    # An external client can submit a new UUID while the supervisor is latched.
    robot.start_goal()
    robot.wait(lambda: len(robot.requests) >= 3)
    assert robot.health["state"] == "ESTOP_LATCHED"
    assert False not in robot.estops


def test_ack_without_terminal_status_blocks_reset_and_escalates(robot):
    robot.delay_terminal = True
    robot.fault = "LOST"
    robot.wait(lambda: robot.requests and robot.health["state"] == "FAULT_CANCELLED")
    robot.fault = None
    robot.wait(lambda: robot.health["localization"]["state"] == "TRACKING")
    denied = robot.trigger(robot.reset)
    assert not denied.success and "goal_active" in denied.message
    robot.wait(lambda: robot.health["state"] == "ESTOP_LATCHED" and True in robot.estops)
    assert len(robot.requests) == 1  # CANCELING is active, but already acknowledged.
    assert "cancel_overdue" in robot.health["fault_reasons"]
    assert robot.health["counters"]["cancel_accepted"] == 1
    assert not robot.trigger(robot.reset).success
    robot.goal.status = GoalStatus.STATUS_CANCELED
    robot.status.publish(GoalStatusArray(status_list=[robot.goal]))
    robot.wait(lambda: not robot.health["goal_active"])
    assert not robot.trigger(robot.reset).success
    robot.estop.publish(Bool(data=False))
    robot.wait(lambda: not robot.health["e_stop"] and robot.health["motion"] is not None)
    assert robot.trigger(robot.reset).success


def test_replayed_walking_status_after_operator_clear_cannot_reset(robot):
    robot.estop.publish(Bool(data=True))
    robot.wait(lambda: robot.health["state"] == "ESTOP_LATCHED"
               and not robot.health["cancel_pending"])
    robot.cached_stamp = robot.get_clock().now().nanoseconds
    robot.estop.publish(Bool(data=False))
    robot.wait(lambda: not robot.health["e_stop"] and robot.health["motion"] is not None
               and not robot.health["motion"]["fsm_valid"])
    assert not robot.trigger(robot.reset).success
    assert not robot.health["allow_new_goals"]
    robot.cached_stamp = None
    robot.wait(lambda: robot.health["motion"]["fsm_valid"])
    assert robot.trigger(robot.reset).success
