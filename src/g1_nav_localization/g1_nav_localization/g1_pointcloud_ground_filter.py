"""Filter 3D Mid-360 PointCloud2 (strip floor, ceiling, G1 self-body) for Nav2 STVL."""

from collections import deque

from rclpy.time import Time
from scipy.spatial.transform import Rotation
import tf2_ros

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

from .ground_filter_logic import GroundFilterConfig, filter_obstacle_cloud_xyz
from .pcd_io import pack_xyz_pointcloud2, unpack_xyz_pointcloud2


class G1PointCloudGroundFilterNode(Node):
    def __init__(self) -> None:
        super().__init__("g1_pointcloud_ground_filter")
        self.declare_parameter("input_topic", "/utlidar/cloud_livox_mid360")
        self.declare_parameter("output_topic", "/g1/obstacle_cloud")
        self.declare_parameter("output_frame", "base_footprint")
        self.declare_parameter("min_z", 0.14)
        self.declare_parameter("max_z", 1.65)
        self.declare_parameter("min_range", 0.36)
        self.declare_parameter("max_range", 12.0)
        self.declare_parameter("voxel_size", 0.06)

        self._output_frame = str(self.get_parameter("output_frame").value)
        self._buffer = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(self._buffer, self)
        self._pending = deque(maxlen=10)
        self._timer = self.create_timer(0.02, self._filter_ready)
        self._config = GroundFilterConfig(
            min_z=float(self.get_parameter("min_z").value),
            max_z=float(self.get_parameter("max_z").value),
            min_range=float(self.get_parameter("min_range").value),
            max_range=float(self.get_parameter("max_range").value),
            voxel_size=float(self.get_parameter("voxel_size").value),
        )

        pub_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._pub = self.create_publisher(
            PointCloud2, str(self.get_parameter("output_topic").value), pub_qos
        )
        self._sub = self.create_subscription(
            PointCloud2,
            str(self.get_parameter("input_topic").value),
            self._on_cloud,
            qos_profile_sensor_data,
        )
        self._fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]

    def _on_cloud(self, msg: PointCloud2) -> None:
        stamp = Time.from_msg(msg.header.stamp)
        if msg.header.frame_id and stamp.nanoseconds > 0:
            self._pending.append((stamp, msg))

    def _filter_ready(self):
        # Do not block the single-threaded TF listener while waiting for odometry.
        while self._pending:
            stamp, msg = self._pending[0]
            age = (self.get_clock().now() - stamp).nanoseconds
            if not 0 <= age <= 500_000_000:
                self._pending.popleft()
                continue
            try:
                tf = self._buffer.lookup_transform(
                    self._output_frame, msg.header.frame_id, stamp
                ).transform
            except tf2_ros.TransformException:
                return
            self._pending.popleft()
            self._publish_cloud(msg, tf)
            return

    def _publish_cloud(self, msg, tf):
        pts = unpack_xyz_pointcloud2(
            bytes(msg.data), msg.fields, msg.point_step, msg.width * msg.height, msg.is_bigendian
        )
        q, t = tf.rotation, tf.translation
        pts = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(pts) + [t.x, t.y, t.z]
        obs = filter_obstacle_cloud_xyz(
            pts,
            self._config,
        )
        raw, count = pack_xyz_pointcloud2(obs)
        out = PointCloud2()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._output_frame
        out.height = 1
        out.width = count
        out.fields = self._fields
        out.is_bigendian = False
        out.point_step = 12
        out.row_step = 12 * count
        out.is_dense = True
        out.data = raw
        self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = G1PointCloudGroundFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
