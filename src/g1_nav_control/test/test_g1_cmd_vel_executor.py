"""ROS 2 node tests for G1CmdVelExecutor E-stop, ramping, and SDK fault safety."""

from geometry_msgs.msg import Twist
import rclpy
from std_msgs.msg import Bool

from g1_nav_control.g1_cmd_vel_executor import G1CmdVelExecutor


class _FaultySink:
    def __init__(self):
        self.current_fsm_id = 500
        self.allowed_fsm_ids = (500, 801)
        self.applied = []
        self.stops = 0
        self.raise_on_apply = False

    def apply(self, vel):
        if self.raise_on_apply:
            raise RuntimeError("transient DDS timeout")
        self.applied.append(vel)
        return "sent"

    def stop(self):
        self.stops += 1
        return "stopped"


def test_executor_estop_and_exception_resilience():
    rclpy.init()
    node = G1CmdVelExecutor()
    sink = _FaultySink()
    node._command_sink = sink
    try:
        cmd = Twist()
        cmd.linear.x = 0.25
        cmd.angular.z = 0.30
        node._on_cmd_vel(cmd)
        node._last_tick_time = node._now_seconds() - 0.1
        node._on_control_tick()
        assert len(sink.applied) == 1
        assert 0.0 < sink.applied[0].vx <= 0.25

        # Engage E-stop -> immediately stops and ignores further cmd_vel
        estop = Bool()
        estop.data = True
        node._on_e_stop(estop)
        assert sink.stops == 1
        node._on_cmd_vel(cmd)
        node._last_tick_time = node._now_seconds() - 0.1
        node._on_control_tick()
        assert len(sink.applied) == 1

        # Clear E-stop & simulate SDK exception -> node survives without raising
        estop.data = False
        node._on_e_stop(estop)
        sink.raise_on_apply = True
        node._on_cmd_vel(cmd)
        node._last_tick_time = node._now_seconds() - 0.1
        node._on_control_tick()
        assert node._last_result == "error"

        # Shutdown triggers explicit stop
        node.shutdown_stop()
        assert sink.stops == 2
    finally:
        node.destroy_node()
        rclpy.shutdown()
