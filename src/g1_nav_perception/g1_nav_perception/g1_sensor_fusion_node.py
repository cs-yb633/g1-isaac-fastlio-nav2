"""Fuse stamped, ground-filtered Mid-360 and D435 observations in base_footprint."""

from functools import partial
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from .cloud_fusion_logic import CloudFusion, FusionConfig
from .ros_cloud import make_cloud, read_xyz


class G1SensorFusionNode(Node):
    def __init__(self, **kwargs):
        super().__init__("g1_sensor_fusion", **kwargs)
        self._frame = self.declare_parameter("output_frame", "base_footprint").value
        if not self._frame:
            raise ValueError("output_frame must be nonempty")
        self._fusion = CloudFusion(FusionConfig(
            mid360_timeout_sec=self.declare_parameter("mid360_timeout_sec", 0.5).value,
            d435_timeout_sec=self.declare_parameter("d435_timeout_sec", 0.5).value,
            sync_slop_sec=self.declare_parameter("sync_slop_sec", 0.08).value,
            voxel_size=self.declare_parameter("voxel_size", 0.04).value,
        ))
        output_topic = self.declare_parameter("output_topic", "/g1/fused_obstacle_cloud").value
        status_topic = self.declare_parameter("status_topic", "/g1/perception_status").value
        self._pub = self.create_publisher(PointCloud2, output_topic, 5)
        self._status_pub = self.create_publisher(String, status_topic, 5)
        self._last_state = None
        self._last_status_ns = 0
        for sensor, topic in (
            ("mid360", "/g1/obstacle_cloud"),
            ("d435", "/g1/d435_obstacle_cloud"),
            ("ground", "/g1/d435_ground_cloud"),
        ):
            topic = self.declare_parameter(sensor + "_topic", topic).value
            if sensor == "ground":
                self._ground_topic = topic
            self.create_subscription(
                PointCloud2,
                topic,
                partial(self._on_cloud, sensor),
                qos_profile_sensor_data,
            )
        self._timer = self.create_timer(0.02, self._tick)

    def _on_cloud(self, sensor: str, msg: PointCloud2):
        stamp = msg.header.stamp
        if msg.header.frame_id != self._frame or stamp.sec < 0 or stamp.nanosec >= 1_000_000_000:
            return
        try:
            points = read_xyz(msg)
        except ValueError as error:
            self.get_logger().warning(
                f"Invalid {sensor} cloud: {error}", throttle_duration_sec=5.0
            )
            return
        self._fusion.add(
            sensor, Time.from_msg(stamp).nanoseconds, points, self.get_clock().now().nanoseconds
        )

    def _tick(self):
        now = self.get_clock().now().nanoseconds
        status, cloud = self._fusion.poll(
            now, expect_ground=self.count_publishers(self._ground_topic) > 0
        )
        if cloud is not None:
            stamp_ns, points = cloud
            self._pub.publish(make_cloud(points, Time(nanoseconds=stamp_ns).to_msg(), self._frame))

        state = status["mode"], status["mid360_healthy"], status["d435_healthy"]
        if state != self._last_state or not 0 <= now - self._last_status_ns < 100_000_000:
            self._status_pub.publish(String(data=json.dumps(status)))
            self._last_state, self._last_status_ns = state, now


def main(args=None):
    rclpy.init(args=args)
    node = G1SensorFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
