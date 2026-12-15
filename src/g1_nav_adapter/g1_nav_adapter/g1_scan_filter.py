"""ROS 2 LaserScan self-body and speckle filter (/scan_raw -> /scan)."""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .scan_filter_logic import ScanFilterConfig, filter_scan_ranges


class G1ScanFilterNode(Node):
    """Filter raw projected Mid-360 scans and publish RELIABLE /scan for SLAM/Nav2."""

    def __init__(self):
        super().__init__("g1_scan_filter")
        self.declare_parameter("input_topic", "/scan_raw")
        self.declare_parameter("output_topic", "/scan")
        self.declare_parameter("min_range", 0.38)
        self.declare_parameter("max_range", 20.0)
        self.declare_parameter("self_box_x_min", -0.30)
        self.declare_parameter("self_box_x_max", 0.30)
        self.declare_parameter("self_box_y_min", -0.36)
        self.declare_parameter("self_box_y_max", 0.36)
        self.declare_parameter("enable_speckle_filter", True)
        self.declare_parameter("speckle_max_jump_m", 0.50)
        self.declare_parameter("use_inf", True)

        self._config = ScanFilterConfig(
            min_range=float(self.get_parameter("min_range").value),
            max_range=float(self.get_parameter("max_range").value),
            self_box_x_min=float(self.get_parameter("self_box_x_min").value),
            self_box_x_max=float(self.get_parameter("self_box_x_max").value),
            self_box_y_min=float(self.get_parameter("self_box_y_min").value),
            self_box_y_max=float(self.get_parameter("self_box_y_max").value),
            enable_speckle_filter=bool(
                self.get_parameter("enable_speckle_filter").value
            ),
            speckle_max_jump_m=float(self.get_parameter("speckle_max_jump_m").value),
            use_inf=bool(self.get_parameter("use_inf").value),
        )

        # Publish RELIABLE so both RELIABLE (slam_toolbox/amcl) and BEST_EFFORT
        # (costmap SensorDataQoS) subscribers receive every scan seamlessly.
        pub_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._publisher = self.create_publisher(
            LaserScan, self.get_parameter("output_topic").value, pub_qos
        )
        self._subscription = self.create_subscription(
            LaserScan,
            self.get_parameter("input_topic").value,
            self._on_scan,
            qos_profile_sensor_data,
        )

    def _on_scan(self, msg: LaserScan):
        filtered = LaserScan()
        filtered.header = msg.header
        filtered.angle_min = msg.angle_min
        filtered.angle_max = msg.angle_max
        filtered.angle_increment = msg.angle_increment
        filtered.time_increment = msg.time_increment
        filtered.scan_time = msg.scan_time
        filtered.range_min = max(msg.range_min, self._config.min_range)
        filtered.range_max = min(msg.range_max, self._config.max_range)
        filtered.ranges = filter_scan_ranges(
            msg.ranges, msg.angle_min, msg.angle_increment, self._config
        )
        filtered.intensities = list(msg.intensities) if msg.intensities else []
        self._publisher.publish(filtered)


def main(args=None):
    rclpy.init(args=args)
    node = G1ScanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
