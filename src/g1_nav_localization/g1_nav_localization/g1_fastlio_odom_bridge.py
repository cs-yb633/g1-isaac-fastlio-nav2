"""Bridge FAST-LIO2 6-DoF /Odometry to G1 planar TF (odom->base_footprint) and /odom."""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

from .fastlio_bridge_logic import FastLioOdomBridge

_POSE_COV = [
    0.01, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.01, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.02,
]


class G1FastLioOdomBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("g1_fastlio_odom_bridge")
        self.declare_parameter("fastlio_odom_topic", "/Odometry")
        self.declare_parameter("planar_odom_topic", "/odom")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("center_frame", "robot_center")
        self.declare_parameter("sensor_x", -0.00368)
        self.declare_parameter("sensor_y", 0.00003)
        self.declare_parameter("sensor_z", 0.472434)
        self.declare_parameter("sensor_roll", math.pi)
        self.declare_parameter("sensor_pitch", 0.05112069379091391)
        self.declare_parameter("sensor_yaw", 0.0)
        self.declare_parameter("nominal_base_height_m", 0.726)
        self.declare_parameter("anchor_origin", True)

        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._center_frame = str(self.get_parameter("center_frame").value)

        if self.declare_parameter("mapping.extrinsic_est_en", True).value:
            raise ValueError("Bridge requires fixed FAST-LIO mapping extrinsics")
        self._bridge = FastLioOdomBridge(
            imu_to_lidar_xyz=self.declare_parameter("mapping.extrinsic_T", [float("nan")] * 3).value,
            imu_to_lidar_rotation=self.declare_parameter("mapping.extrinsic_R", [float("nan")] * 9).value,
            base_to_lidar_xyz=(
                float(self.get_parameter("sensor_x").value),
                float(self.get_parameter("sensor_y").value),
                float(self.get_parameter("sensor_z").value),
            ),
            base_to_lidar_rpy=(
                float(self.get_parameter("sensor_roll").value),
                float(self.get_parameter("sensor_pitch").value),
                float(self.get_parameter("sensor_yaw").value),
            ),
            nominal_base_height_m=float(self.get_parameter("nominal_base_height_m").value),
            anchor_origin=bool(self.get_parameter("anchor_origin").value),
        )

        self._tf_broadcaster = TransformBroadcaster(self)
        pub_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._odom_pub = self.create_publisher(
            Odometry, str(self.get_parameter("planar_odom_topic").value), pub_qos
        )
        self._sub = self.create_subscription(
            Odometry,
            str(self.get_parameter("fastlio_odom_topic").value),
            self._on_odom,
            qos_profile_sensor_data,
        )

    @staticmethod
    def _make_tf(stamp, parent: str, child: str, tf_tuple) -> TransformStamped:
        t, q = tf_tuple
        msg = TransformStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = parent
        msg.child_frame_id = child
        msg.transform.translation.x = t[0]
        msg.transform.translation.y = t[1]
        msg.transform.translation.z = t[2]
        msg.transform.rotation.x = q[0]
        msg.transform.rotation.y = q[1]
        msg.transform.rotation.z = q[2]
        msg.transform.rotation.w = q[3]
        return msg

    def _on_odom(self, msg: Odometry) -> None:
        if msg.header.frame_id != "camera_init" or msg.child_frame_id != "body":
            self.get_logger().warning("Unexpected FAST-LIO frames", throttle_duration_sec=5.0)
            return
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        out = self._bridge.update(stamp_sec, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        if out is None:
            self.get_logger().warning("Rejected invalid FAST-LIO2 odometry sample", throttle_duration_sec=5.0)
            return

        odom_to_base, base_to_center, twist = out
        self._tf_broadcaster.sendTransform([
            self._make_tf(msg.header.stamp, self._odom_frame, self._base_frame, odom_to_base),
            self._make_tf(msg.header.stamp, self._base_frame, self._center_frame, base_to_center),
        ])

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = odom_to_base[0][0]
        odom.pose.pose.position.y = odom_to_base[0][1]
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = odom_to_base[1][0]
        odom.pose.pose.orientation.y = odom_to_base[1][1]
        odom.pose.pose.orientation.z = odom_to_base[1][2]
        odom.pose.pose.orientation.w = odom_to_base[1][3]
        odom.pose.covariance = list(_POSE_COV)
        odom.twist.twist.linear.x = twist.vx
        odom.twist.twist.linear.y = twist.vy
        odom.twist.twist.angular.z = twist.wz
        odom.twist.covariance = list(_POSE_COV)
        self._odom_pub.publish(odom)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = G1FastLioOdomBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
