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


def test_localization_loss_timeout_and_no_command_replay():
    import json
    from std_msgs.msg import String
    rclpy.init(args=["--ros-args", "-p", "require_localization:=true"])
    node = G1CmdVelExecutor()
    sink = node._command_sink = _FaultySink()
    cmd = Twist()
    cmd.linear.x = 0.2

    def scan():
        from sensor_msgs.msg import LaserScan
        msg = LaserScan(angle_increment=0.01, range_min=.2, range_max=20., ranges=[2.] * 629)
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        node._on_scan(msg)

    def health(state):
        node._on_health(String(data=json.dumps(dict(
            stamp_ns=node.get_clock().now().nanoseconds, state=state,
            localized=state != "LOST", tf_valid=True,
        ))))

    def tick():
        node._last_tick_time = node._now_seconds() - .1
        node._on_control_tick()

    try:
        node._on_cmd_vel(cmd)
        tick()
        assert not sink.applied
        health("TRACKING")
        assert not node._check_localization()
        scan()
        health("TRACKING")
        node._on_cmd_vel(cmd)
        tick()
        assert len(sink.applied) == 1
        health("LOST")
        assert sink.stops == 1
        health("TRACKING")
        tick()
        assert len(sink.applied) == 1
        node._on_cmd_vel(cmd)
        tick()
        node._health_received -= 400_000_000
        tick()
        assert sink.stops == 2
        health("TRACKING")
        node._on_cmd_vel(cmd)
        tick()
        node._on_cmd_vel(Twist())
        assert sink.stops == 3
        node._on_cmd_vel(cmd)
        tick()
        node._scan_stamp -= 400_000_000
        tick()
        assert sink.stops == 4
        assert node._watchdog.desired.is_zero
        scan()
        health("TRACKING")
        tick()
        assert len(sink.applied) == 4
        node._on_health(String(data="{"))
        assert not node._check_localization()
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_read_only_status_polls_while_idle_and_stopped_and_invalidates_at_clear(monkeypatch):
    import json
    from time import monotonic, sleep
    from unittest.mock import Mock

    from g1_nav_control.loco_command_sink import LocoCommandSink

    backend = Mock()
    backend.get_fsm_id.return_value = 500
    monkeypatch.setattr(
        "g1_nav_control.g1_cmd_vel_executor.LocoCommandSink",
        lambda **kw: LocoCommandSink(backend_factory=lambda: backend, **kw),
    )
    rclpy.init(args=["--ros-args", "-p", "dry_run:=false", "-p", "enable_motion:=false"])
    node = G1CmdVelExecutor()
    node._status_pub = Mock()

    def wait_status(condition):
        deadline = monotonic() + 2.
        while monotonic() < deadline:
            node._publish_status()
            status = json.loads(node._status_pub.publish.call_args.args[0].data)
            if condition(status):
                return status
            sleep(0.01)
        raise AssertionError(status)

    try:
        first = wait_status(lambda s: s["fsm_valid"])
        idle = wait_status(lambda s: s["fsm_stamp_ns"] > first["fsm_stamp_ns"])
        assert idle["fsm_id"] == 500
        node._on_e_stop(Bool(data=True))
        backend.get_fsm_id.return_value = 0
        stopped = wait_status(lambda s: s["e_stop"] and s["fsm_id"] == 0)
        assert stopped["fsm_valid"] and stopped["fsm_stamp_ns"] > idle["fsm_stamp_ns"]
        backend.get_fsm_id.side_effect = TimeoutError("fake SDK timeout")
        node._on_e_stop(Bool(data=False))
        failed = wait_status(lambda s: not s["e_stop"])
        assert not failed["fsm_valid"] and failed["fsm_id"] is None
        attempts = backend.get_fsm_id.call_count
        wait_status(lambda s: backend.get_fsm_id.call_count > attempts and not s["fsm_valid"])
        backend.get_fsm_id.return_value = 801
        backend.get_fsm_id.side_effect = None
        ready = wait_status(lambda s: s["fsm_valid"])
        assert ready["fsm_id"] == 801 and ready["fsm_stamp_ns"] > stopped["fsm_stamp_ns"]
        backend.set_velocity.assert_not_called()
        backend.stop_move.assert_not_called()
    finally:
        node.destroy_node()
        rclpy.shutdown()
