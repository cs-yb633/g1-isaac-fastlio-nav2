"""Record synchronized local scans and odometry, close loops and serve map snapshots."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import json
import math
from pathlib import Path
from threading import BoundedSemaphore

from geometry_msgs.msg import PoseStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry, Path as PathMsg
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger

from g1_nav_localization.fastlio_bridge_logic import quat_to_yaw
from g1_nav_localization.pcd_io import unpack_xyz_pointcloud2, voxel_downsample

from .backend import LoopClosureBackend, PgoConfig
from .keyframe_store import Keyframe, KeyframeStore, check_coordinates, is_keyframe


def _local_points(cloud: PointCloud2, quat, yaw: float, voxel_size: float):
    """Remove row padding and level body points without applying the graph yaw twice."""
    width_bytes = cloud.width * cloud.point_step
    if (cloud.height == 0 or cloud.width == 0 or cloud.row_step < width_bytes
            or len(cloud.data) != cloud.height * cloud.row_step
            or any(f.offset + 4 > cloud.point_step for f in cloud.fields if f.name in ("x", "y", "z"))):
        raise ValueError("Malformed PointCloud2 layout")
    data = bytes(cloud.data)
    if cloud.row_step != width_bytes:
        rows = np.frombuffer(data, dtype=np.uint8).reshape(cloud.height, cloud.row_step)
        data = rows[:, :width_bytes].tobytes()
    points = unpack_xyz_pointcloud2(
        data, cloud.fields, cloud.point_step, cloud.width * cloud.height, cloud.is_bigendian,
    )
    tilt = Rotation.from_euler("z", -yaw) * Rotation.from_quat(quat)
    points = tilt.apply(points)
    check_coordinates(points, "Local XYZ")
    points = voxel_downsample(points, voxel_size)
    if len(points) < 10:
        raise ValueError("Insufficient finite XYZ returns")
    return points


class G1PgoNode(Node):
    """Serialize persistence, detection, optimization and saves on a bounded worker."""

    def __init__(self):
        super().__init__("g1_pgo_node")
        self._output = Path(self.declare_parameter("output_dir", "maps/pgo").value).expanduser()
        self._odom_frame = self.declare_parameter("odom_frame", "camera_init").value
        self._local_frame = self.declare_parameter("local_frame", "body").value
        self._map_frame = self.declare_parameter("map_frame", "map").value
        rpy = self.declare_parameter("world_to_level_rpy", [0., 0., 0.]).value
        if len(rpy) != 3 or not np.isfinite(rpy).all():
            raise ValueError("world_to_level_rpy requires three finite angles")
        self._level = Rotation.from_euler("xyz", rpy)
        self._translation = self.declare_parameter("keyframe_translation_m", 0.75).value
        self._rotation = self.declare_parameter("keyframe_rotation_rad", math.radians(15)).value
        self._scan_voxel = self.declare_parameter("scan_voxel_size", 0.08).value
        slop = self.declare_parameter("sync_slop_sec", 0.05).value
        if not all(math.isfinite(x) and x > 0 for x in (self._scan_voxel, slop)):
            raise ValueError("Expected positive scan_voxel_size and sync_slop_sec")
        if not all(math.isfinite(x) and x >= 0 for x in (self._translation, self._rotation)):
            raise ValueError("Invalid keyframe thresholds")
        config = PgoConfig(**{
            name: self.declare_parameter(name, value).value
            for name, value in asdict(PgoConfig()).items()
        })
        store = KeyframeStore(self._output / "keyframes")
        if len(store):
            raise FileExistsError(f"Use a fresh output_dir or replay {store.directory} offline")
        self._backend = LoopClosureBackend(store, config)
        self._snapshot = self._backend.status()
        self._last_odom_stamp = 0.0
        self._invalid = 0
        self._dropped = 0
        self._fatal = ""
        self._solve_error = ""
        self._slots = BoundedSemaphore(8)
        self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="pgo")

        self._status_pub = self.create_publisher(String, "/g1/pgo_status", 10)
        self._path_pub = self.create_publisher(
            PathMsg, "/g1/pgo_path", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        odom = Subscriber(
            self, Odometry, self.declare_parameter("odom_topic", "/Odometry").value,
            qos_profile=qos_profile_sensor_data,
        )
        cloud = Subscriber(
            self, PointCloud2, self.declare_parameter("cloud_topic", "/cloud_registered_body").value,
            qos_profile=qos_profile_sensor_data,
        )
        self._sync = ApproximateTimeSynchronizer([odom, cloud], queue_size=12, slop=slop)
        self._sync.registerCallback(self._enqueue)
        self.create_timer(0.5, self._publish_status)
        # Waiting for the snapshot must not stall subscription callbacks or status.
        self._save_group = MutuallyExclusiveCallbackGroup()
        self.create_service(
            Trigger, "/g1/pgo/optimize_and_save", self._save, callback_group=self._save_group,
        )

    def _enqueue(self, odom, cloud):
        if self._fatal or not self._slots.acquire(blocking=False):
            self._dropped += 1
            return
        self._worker.submit(self._consume, odom, cloud)

    def _extract(self, odom, cloud):
        if (odom.header.frame_id != self._odom_frame or odom.child_frame_id != self._local_frame
                or cloud.header.frame_id != self._local_frame):
            raise ValueError("Expected odometry child and local cloud in the same configured frame")
        stamp = cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9
        odom_stamp = odom.header.stamp.sec + odom.header.stamp.nanosec * 1e-9
        last = self._backend.store.metadata
        if not math.isfinite(stamp) or stamp <= 0 or (last and stamp <= last[-1].stamp_sec):
            raise ValueError("Invalid or out-of-order cloud timestamp")
        if not math.isfinite(odom_stamp) or odom_stamp <= self._last_odom_stamp:
            raise ValueError("Invalid or out-of-order odometry timestamp")
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        quat = np.array([q.x, q.y, q.z, q.w])
        norm = np.linalg.norm(quat)
        # Match FastLioOdomBridge before a corrupt first sample becomes the fixed anchor.
        check_coordinates([p.x, p.y, p.z], "Odometry XYZ")
        if not math.isfinite(norm) or abs(norm - 1.) > 0.01:
            raise ValueError("Invalid odometry position or quaternion")
        # Rotate both the trajectory and the cloud basis if the FAST-LIO
        # initialization frame is tilted or inverted with respect to gravity.
        x, y, z = self._level.apply([p.x, p.y, p.z])
        check_coordinates([x, y, z], "Leveled XYZ")
        quat = (self._level * Rotation.from_quat(quat)).as_quat()
        yaw = quat_to_yaw(quat)
        pose = np.array([x, y, yaw])
        frame = None
        if is_keyframe(last[-1].pose if last else None, pose, self._translation, self._rotation):
            frame = Keyframe(stamp, pose, float(z), _local_points(cloud, quat, yaw, self._scan_voxel))
        self._last_odom_stamp = odom_stamp
        return frame

    def _consume(self, odom, cloud):
        try:
            if self._fatal:
                return
            try:
                frame = self._extract(odom, cloud)
            except ValueError as exc:
                self._invalid += 1
                self.get_logger().warning(f"Skipped input pair: {exc}", throttle_duration_sec=2.0)
                return
            if frame is None:
                return
            self._backend.store.append(frame)
            if self._backend.process(frame):
                try:
                    self._backend.optimize()
                    self._solve_error = ""
                except (RuntimeError, ArithmeticError) as exc:
                    # Keep recording. A later loop or Trigger can retry the solve.
                    self._solve_error = str(exc)
                    self.get_logger().warning(self._solve_error)
            self._snapshot = self._backend.status()
            self._publish_path()
        except Exception as exc:  # Preserve the on-disk sequence for offline recovery.
            self._fatal = f"PGO recording stopped: {exc}"
            self.get_logger().error(self._fatal)
        finally:
            self._slots.release()

    def _publish_status(self):
        status = {
            **self._snapshot, "invalid_pairs": self._invalid, "dropped_pairs": self._dropped,
            "error": self._fatal or self._solve_error,
        }
        self._status_pub.publish(String(data=json.dumps(status)))

    def _publish_path(self):
        path = PathMsg()
        path.header.frame_id = self._map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for frame, (x, y, yaw) in zip(self._backend.store.metadata, self._backend.path_poses()):
            msg = PoseStamped()
            msg.header.frame_id = self._map_frame
            msg.header.stamp = Time(nanoseconds=round(frame.stamp_sec * 1e9)).to_msg()
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(x), float(y), frame.z
            msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(msg)
        self._path_pub.publish(path)

    def _save_snapshot(self):
        if self._fatal:
            raise RuntimeError(self._fatal)
        snapshot = self._backend.snapshot()
        self._solve_error = ""
        self._snapshot = self._backend.status()
        self._publish_path()
        return snapshot

    def _save(self, request, response):
        # Drain all pairs enqueued ahead of the save request.
        try:
            snapshot = self._worker.submit(self._save_snapshot).result()
            # The service thread rebuilds the frozen prefix while recording continues.
            report = snapshot.save(self._output)
            response.message = json.dumps({"output_dir": str(self._output), **report})
            response.success = True
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    def destroy_node(self):
        self._worker.shutdown(wait=True)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = G1PgoNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
