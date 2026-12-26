"""Read-only CLI and an isolated ROS graph with live sensor and TF messages."""

import json
from pathlib import Path
from uuid import uuid4

from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import qos_profile_action_status_default
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from g1_nav_supervisor.g1_preflight_check import main
from g1_nav_supervisor.online_checker import _observe, _Stream, _localization


def test_cli_offline_and_json(tmp_path, capsys):
    src = Path(__file__).resolve().parents[2]
    params = src / "g1_nav_bringup/config/nav2_mppi_stvl_params.yaml"
    (tmp_path / "map.pgm").write_bytes(b"P5\n2 1\n255\n\xfe\x00")
    (tmp_path / "map_3d.pcd").write_text("POINTS 1\nDATA ascii\n0 0 0\n")
    grid = tmp_path / "map.yaml"
    grid.write_text("image: map.pgm\nresolution: 1\norigin: [0,0,0]\nnegate: 0\n"
                    "occupied_thresh: 0.65\nfree_thresh: 0.196\n")
    points = tmp_path / "waypoints.yaml"
    args = ["--map-yaml", str(grid), "--waypoints", str(points), "--params", str(params)]
    for x, expected in enumerate((0, 1, 1)):
        points.write_text(f"waypoints:\n  dock: {{x: {x}, y: 0, yaw: 0}}\n")
        report = tmp_path / f"preflight-{x}.json"
        assert main([*args, "--json-out", str(report)]) == expected
        data = json.loads(report.read_text())
        assert data["ok"] is (expected == 0)
        assert bool([c for c in data["checks"] if not c["ok"]]) is bool(expected)
        assert ("[FAIL]" if expected else "[PASS]") in capsys.readouterr().out

    original = points.read_bytes()
    assert main([*args, "--json-out", str(points)]) == 2
    assert points.read_bytes() == original


def test_cli_combined_missing_inputs_and_ros_failure(tmp_path, monkeypatch):
    def failed(_duration):
        raise RuntimeError("graph unavailable")

    monkeypatch.setattr("g1_nav_supervisor.online_checker.check_online", failed)
    report = tmp_path / "failed.json"
    assert main(["--offline", "--online", "--map-yaml", str(tmp_path / "missing"),
                 "--json-out", str(report)]) == 1
    checks = json.loads(report.read_text())["checks"]
    assert {"map", "ROS 2"} <= {c["name"] for c in checks if not c["ok"]}
    with pytest.raises(SystemExit):
        main(["--online", "--duration-sec", "nan"])


def test_rate_replay_and_source_age():
    stream = _Stream(4, 0.35, _localization)
    msg = String(data=json.dumps(dict(state="TRACKING", tf_valid=True, stamp_ns=1)))
    stream.receive(msg)
    assert not stream.result("test", 1, stream.received, 1)["ok"]
    stream.receive(msg)
    assert not stream.result("test", 0.1, stream.received, 1)["ok"]
    assert "duplicate" in stream.fault
    stale = _Stream(4, 0.35, _localization, count=8, received=1, stamp=1)
    assert not stale.result("test", 1, 1, 400_000_000)["ok"]
    assert not stale.result("test", 3, 1, 2)["ok"]


def _transform(parent, child, stamp):
    tf = TransformStamped(child_frame_id=child)
    tf.header.frame_id, tf.header.stamp = parent, stamp
    tf.transform.rotation.w = 1.0
    return tf


@pytest.fixture
def graph():
    ns = "/check_" + uuid4().hex
    rclpy.init(domain_id=83, args=["--ros-args", "-r", "/tf:=" + ns + "/tf",
                                   "-r", "/tf_static:=" + ns + "/tf_static"])
    peer = rclpy.create_node("robot", namespace=ns)
    reader = rclpy.create_node("reader", namespace=ns)
    executor = rclpy.get_global_executor()
    executor.add_node(peer)
    try:
        yield peer, reader
    finally:
        executor.remove_node(peer)
        peer.destroy_node()
        reader.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("healthy", [True, False])
def test_preflight_reads_live_graph_and_never_calls_cancel(graph, healthy):
    peer, reader = graph
    requests = []
    peer.create_service(CancelGoal, "navigate_to_pose/_action/cancel_goal",
                        lambda req, resp: requests.append(req) or resp)
    peer.create_publisher(GoalStatusArray, "navigate_to_pose/_action/status",
                          qos_profile_action_status_default)
    tf, static = TransformBroadcaster(peer), StaticTransformBroadcaster(peer)
    if healthy:
        stamp = peer.get_clock().now().to_msg()
        static.sendTransform(_transform("robot_center", "livox_frame", stamp))
    odom = peer.create_publisher(Odometry, "odom", 5)
    scan = peer.create_publisher(LaserScan, "scan", 5)
    cloud = peer.create_publisher(PointCloud2, "g1/obstacle_cloud", 5)
    loc = peer.create_publisher(String, "g1/localization_status", 5)
    motion = peer.create_publisher(String, "g1/motion_status", 5)
    health = peer.create_publisher(String, "g1/system_health", 5)
    stop = peer.create_publisher(Bool, "g1/e_stop", 5)

    def publish():
        now = peer.get_clock().now()
        stamp = now.to_msg()
        tf.sendTransform([_transform("map", "odom", stamp),
                          _transform("odom", "base_footprint", stamp),
                          _transform("base_footprint", "robot_center", stamp)])
        od = Odometry(child_frame_id="base_footprint")
        od.header.frame_id, od.header.stamp = "odom", stamp
        odom.publish(od)
        laser = LaserScan(angle_increment=0.1, range_max=10.0, ranges=[1.0] * 63)
        laser.header.frame_id, laser.header.stamp = "base_footprint", stamp
        scan.publish(laser)
        pc = PointCloud2()
        pc.header = laser.header
        cloud.publish(pc)
        loc.publish(String(data=json.dumps(dict(
            state="TRACKING" if healthy else "LOST", tf_valid=True, stamp_ns=now.nanoseconds))))
        motion.publish(String(data=json.dumps(dict(
            e_stop=False, fsm_id=801 if healthy else None, last_result="idle"))))
        health.publish(String(data=json.dumps(dict(
            state="READY" if healthy else "ESTOP_LATCHED", allow_new_goals=healthy,
            stamp_ns=now.nanoseconds))))
        stop.publish(Bool(data=not healthy))

    peer.create_timer(0.04, publish)
    result = _observe(reader, 0.7)
    failed = {c["name"] for c in result if not c["ok"]}
    if healthy:
        assert not failed, result
    else:
        assert {"/g1/e_stop", "/g1/localization_status", "/g1/motion_status",
                "/g1/system_health", "TF robot_center -> livox_frame"} <= failed
    assert not requests
    publishers = peer.get_publisher_names_and_types_by_node("reader", reader.get_namespace())
    assert not {topic for topic, _ in publishers} - {"/parameter_events", "/rosout"}
