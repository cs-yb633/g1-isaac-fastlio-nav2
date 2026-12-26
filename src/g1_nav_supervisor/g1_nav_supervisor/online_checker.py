"""Bounded, passive observation of the V2 navigation graph."""

from dataclasses import dataclass
import json
import time
from typing import Callable

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, String
import tf2_ros
import yaml

from .heartbeats import valid_odom, valid_scan
from .preflight_checker import OBSTACLE_TOPICS, _yaml, obstacle_topics
from .supervisor_fsm import FSM_MAX_AGE_NS, WALKING_FSM_IDS, parse_localization, parse_motion


def _check(name, ok, detail):
    return {"name": name, "ok": ok, "detail": detail}


def _sensor(msg):
    if isinstance(msg, Odometry):
        if not valid_odom(msg):
            raise ValueError("expected odom -> base_footprint")
    elif msg.header.frame_id != "base_footprint":
        raise ValueError("expected base_footprint")
    if isinstance(msg, LaserScan) and not valid_scan(msg):
        raise ValueError("incomplete scan or no valid return")
    return Time.from_msg(msg.header.stamp).nanoseconds, ""


def _localization(msg):
    status = parse_localization(msg.data)
    if status.state != "TRACKING" or not status.tf_valid:
        raise ValueError(f"{status.state}, tf_valid={status.tf_valid}, {status.reject_reason}")
    return status.stamp_ns, status.state


def _motion(msg):
    status = parse_motion(msg.data)
    if (status.e_stop or not status.fsm_valid or status.fsm_id not in WALKING_FSM_IDS
            or status.last_result in ("error", "fsm_rejected")):
        raise ValueError(
            f"fsm_id={status.fsm_id}, valid={status.fsm_valid}, "
            f"e_stop={status.e_stop}, last_result={status.last_result}"
        )
    return status.fsm_stamp_ns, f"fsm_id={status.fsm_id}"


def _supervisor(msg):
    data = json.loads(msg.data)
    if not isinstance(data, dict) or type(data.get("stamp_ns")) is not int:
        raise ValueError("invalid supervisor status")
    if data.get("state") != "READY" or data.get("allow_new_goals") is not True:
        raise ValueError(f"supervisor not ready: {data.get('state')}")
    return data["stamp_ns"], "READY"


@dataclass
class _Stream:
    min_hz: float
    max_age: float
    decode: Callable
    count: int = 0
    received: float = 0.0
    stamp: int = 0
    detail: str = ""
    fault: str = ""

    def receive(self, msg, ros_ns=None):
        # A later good sample must not erase a fault inside the test window.
        now = time.monotonic()
        try:
            stamp, self.detail = self.decode(msg)
            if stamp is not None:
                if stamp <= self.stamp:
                    raise ValueError("zero, duplicate or regressing timestamp")
                if ros_ns is not None and not 0 <= ros_ns - stamp <= self.max_age * 1e9:
                    raise ValueError("stale or future source timestamp")
                self.stamp = stamp
            if self.count and now - self.received > self.max_age:
                raise ValueError("heartbeat gap")
        except (ValueError, TypeError, OverflowError) as exc:
            self.fault = self.fault or str(exc) or "invalid data"
        self.count += 1
        self.received = now

    def result(self, name, elapsed, now, ros_ns):
        if not self.count:
            return _check(name, False, "no messages received")
        hz = self.count / elapsed
        age = now - self.received
        if self.stamp:
            source_age = (ros_ns - self.stamp) * 1e-9
            if source_age < 0:
                self.fault = self.fault or "future timestamp"
            age = max(age, source_age)
        ok = self.count >= 2 and hz >= self.min_hz and age <= self.max_age and not self.fault
        detail = (f"{hz:.2f} Hz (min {self.min_hz:g}, need >=2 samples), "
                  f"age {age:.3f} s (max {self.max_age:g}) {self.fault or self.detail}")
        return _check(name, ok, detail.strip())


def _tf_checks(buffer, ros_ns):
    # A lookup alone can succeed through a different parent. Check actual
    # edges as well as a common timestamp across the entire chain.
    frames = yaml.safe_load(buffer.all_frames_as_yaml()) or {}
    chain = ("map", "odom", "base_footprint", "robot_center", "livox_frame")
    for parent, child in zip(chain, chain[1:]):
        actual = frames.get(child, {}).get("parent")
        name = f"TF {parent} -> {child}"
        if actual != parent:
            yield _check(name, False, f"observed parent: {actual}")
            continue
        try:
            transform = buffer.lookup_transform(parent, child, Time())
            stamp = Time.from_msg(transform.header.stamp).nanoseconds
            if child == "livox_frame" and stamp == 0:
                yield _check(name, True, "static")
                continue
            age = (ros_ns - stamp) * 1e-9
            yield _check(name, stamp > 0 and 0 <= age <= 0.35, f"age {age:.3f} s")
        except tf2_ros.TransformException as exc:
            yield _check(name, False, str(exc))
    yield _check("TF map -> livox_frame",
                 buffer.can_transform(chain[0], chain[-1], Time()), "common timestamp")


def _observe(node, duration_sec, configured_topics=None):
    streams = {
        "scan": (LaserScan, _Stream(4, 0.35, _sensor)),
        "odom": (Odometry, _Stream(4, 0.35, _sensor)),
        **{topic.lstrip("/"): (PointCloud2, _Stream(3, 0.5, _sensor))
           for topic in OBSTACLE_TOPICS.values()},
        "g1/localization_status": (String, _Stream(4, 0.35, _localization)),
        "g1/motion_status": (String, _Stream(1, FSM_MAX_AGE_NS * 1e-9, _motion)),
        "g1/system_health": (String, _Stream(2, 0.6, _supervisor)),
    }
    for name, (msg_type, stream) in streams.items():
        node.create_subscription(
            msg_type, name,
            lambda msg, s=stream: s.receive(msg, node.get_clock().now().nanoseconds),
            qos_profile_sensor_data,
        )

    estop = False

    def observe_stop(msg):
        nonlocal estop
        estop |= msg.data

    node.create_subscription(Bool, "g1/e_stop", observe_stop, 10)
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)
    start = time.monotonic()
    deadline = start + duration_sec
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=max(0.0, deadline - time.monotonic()))
        now = time.monotonic()
        ros_ns = node.get_clock().now().nanoseconds
        checks = [_check("/g1/e_stop", not estop, f"stop observed: {estop}")]
        # Observe both candidates during discovery. A running fusion node can
        # subscribe to the raw cloud even when STVL uses only the fused output.
        live = {topic for topic in OBSTACLE_TOPICS.values()
                if any(sub.node_name == "local_costmap" for sub in
                       node.get_subscriptions_info_by_topic(topic.lstrip("/")))}
        if configured_topics and live:
            checks.append(_check("STVL topics", live == set(configured_topics),
                                 f"configured {configured_topics}, observed {sorted(live)}"))
        required = configured_topics or live or (OBSTACLE_TOPICS["mid360_3d_obstacles"],)
        for name, (_, stream) in streams.items():
            if "/" + name in OBSTACLE_TOPICS.values() and "/" + name not in required:
                continue
            if name == "g1/system_health" and not stream.count and not node.count_publishers(name):
                continue  # The standalone supervisor is optional in the V2 launch.
            checks.append(stream.result("/" + name, now - start, now, ros_ns))
        checks.extend(_tf_checks(buffer, ros_ns))

        # Action status is event-driven. Check discovery without sending goals or RPCs.
        status = "navigate_to_pose/_action/status"
        status_type = "action_msgs/msg/GoalStatusArray"
        pubs = node.get_publishers_info_by_topic(status)
        checks.append(_check("/" + status, any(p.topic_type == status_type for p in pubs),
                             f"expected publisher {status_type}"))
        cancel = node.resolve_service_name("navigate_to_pose/_action/cancel_goal")
        srv_type = "action_msgs/srv/CancelGoal"
        services = dict(node.get_service_names_and_types())
        checks.append(_check(cancel, srv_type in services.get(cancel, []),
                             f"expected service {srv_type}"))
        return checks
    finally:
        listener.unregister()


def check_online(duration_sec, params=None):
    topics = obstacle_topics(_yaml(params)) if params is not None else None
    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node("g1_preflight_check", enable_rosout=False,
                                 start_parameter_services=False)
        return _observe(node, duration_sec, topics)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
