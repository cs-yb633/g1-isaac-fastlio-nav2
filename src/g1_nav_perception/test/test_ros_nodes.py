"""Humble executor and DDS tests. No camera, robot, odometry or motion nodes."""

import json
from pathlib import Path
import time

from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from g1_nav_perception.d435_depth_processor import d435_transform
from g1_nav_perception.g1_d435_obstacle_node import G1D435ObstacleNode
from g1_nav_perception.g1_sensor_fusion_node import G1SensorFusionNode
from g1_nav_perception.ros_cloud import make_cloud, read_xyz

CONFIG = Path(__file__).resolve().parents[1] / "config"
BASE = "base_footprint"


class Graph:
    def __init__(self):
        self.executor = SingleThreadedExecutor()
        self.peer = Node("t2_simulated_sensors")
        self.executor.add_node(self.peer)

    def add(self, cls, args=None, **overrides):
        params = [Parameter(k, value=v) for k, v in overrides.items()]
        node = cls(parameter_overrides=params, cli_args=args)
        self.executor.add_node(node)
        return node

    def publisher(self, topic, cls=PointCloud2):
        return self.peer.create_publisher(cls, topic, qos_profile_sensor_data)

    def capture(self, topic, cls=PointCloud2, decode=lambda msg: msg):
        messages = []
        self.peer.create_subscription(cls, topic, lambda msg: messages.append(decode(msg)), 20)
        return messages

    def wait(self, condition, timeout=3.0):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                pytest.fail("timed out waiting for ROS graph or callback")
            self.executor.spin_once(timeout_sec=0.02)

    def stamp(self, offset=0):
        return Time(nanoseconds=self.peer.get_clock().now().nanoseconds + offset).to_msg()


@pytest.fixture
def graph():
    rclpy.init(args=[])
    graph = Graph()
    try:
        yield graph
    finally:
        for node in graph.executor.get_nodes():
            node.destroy_node()
        graph.executor.shutdown()
        rclpy.shutdown()


def pose(frame, stamp, x=0., z=0.):
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = BASE
    t.child_frame_id = frame
    t.transform.translation.x = x
    t.transform.translation.z = z
    t.transform.rotation.w = 1.
    return t


def test_watchdogs_and_recovery_over_dds(graph):
    graph.add(G1SensorFusionNode, d435_timeout_sec=0.20, mid360_timeout_sec=0.45,
              sync_slop_sec=0.04)
    states = graph.capture("/g1/perception_status", String, lambda msg: json.loads(msg.data))
    clouds = graph.capture("/g1/fused_obstacle_cloud")
    lidar = graph.publisher("/g1/obstacle_cloud")
    depth = graph.publisher("/g1/d435_obstacle_cloud")
    graph.wait(lambda: lidar.get_subscription_count() and depth.get_subscription_count()
               and states)
    assert states[-1]["mode"] == "fault"

    near, far = [[0.30, 0.01, 0.08]], [[1.01, 0.01, 0.21]]
    depth.publish(make_cloud(near, graph.stamp(), "camera_link"))
    depth.publish(make_cloud(near, graph.stamp(10**9), BASE))
    lidar.publish(make_cloud(far, graph.stamp(-10**9), BASE))
    lidar.publish(make_cloud(far, Time().to_msg(), BASE))
    graph.wait(lambda: len(states) >= 2)
    assert not clouds and all(s["mode"] == "fault" for s in states)

    def pair():
        stamp = graph.stamp()
        lidar.publish(make_cloud(far, stamp, BASE))
        depth.publish(make_cloud(near + far, stamp, BASE))
        graph.wait(lambda: clouds and clouds[-1].header.stamp == stamp
                   and states[-1]["mode"] == "fused")
        assert states[-1]["mid360_healthy"] and states[-1]["d435_healthy"]
        assert clouds[-1].header.frame_id == BASE
        np.testing.assert_allclose(read_xyz(clouds[-1]), near + far)

    pair()
    graph.wait(lambda: not states[-1]["d435_healthy"])
    stamp = graph.stamp()
    lidar.publish(make_cloud(far, stamp, BASE))
    graph.wait(lambda: states[-1]["mode"] == "mid360_only" and clouds[-1].header.stamp == stamp)
    assert not states[-1]["d435_healthy"] and states[-1]["mid360_healthy"]
    np.testing.assert_allclose(read_xyz(clouds[-1]), far)
    pair()

    graph.wait(lambda: states[-1]["mode"] == "fault")
    stamp = graph.stamp()
    depth.publish(make_cloud(near, stamp, BASE))
    graph.wait(lambda: states[-1]["mode"] == "degraded_d435_only"
               and clouds[-1].header.stamp == stamp)
    assert states[-1]["d435_healthy"] and not states[-1]["mid360_healthy"]
    np.testing.assert_allclose(read_xyz(clouds[-1]), near)


def test_stamped_cloud_tf_and_confirmed_drop_reach_fused_output(graph):
    camera = graph.add(G1D435ObstacleNode, input_mode="pointcloud")
    graph.add(G1SensorFusionNode)
    raw = graph.publisher("/camera/depth/color/points")
    lidar = graph.publisher("/g1/obstacle_cloud")
    output = graph.capture("/g1/d435_obstacle_cloud")
    fused = graph.capture("/g1/fused_obstacle_cloud")
    alerts = graph.capture("/g1/negative_obstacle_warning", Bool, lambda msg: msg.data)
    graph.wait(lambda: raw.get_subscription_count() and lidar.get_subscription_count()
               and camera.count_subscribers("/g1/d435_obstacle_cloud") == 2)

    # A linear translation gives +0.10 m at acquisition and +0.20 m at latest TF.
    x, y = np.meshgrid(np.arange(0.20, 1.50, 0.03), np.arange(-0.4, 0.4, 0.03))
    xyz = np.column_stack((x.ravel(), y.ravel(), np.where(x.ravel() > 0.9, -0.25, 0.)))
    xyz[(xyz[:, 0] < 0.24) & (abs(xyz[:, 1]) < 0.12), 2] = 0.08
    for index in (1, 2):
        stamp = graph.stamp()
        ns = Time.from_msg(stamp).nanoseconds
        for delta, dx in ((-5_000_000, 0.), (5_000_000, 0.2)):
            tf = pose("d435_link", Time(nanoseconds=ns + delta).to_msg(), x=dx)
            camera._buffer.set_transform(tf, "sim")
        raw.publish(make_cloud(xyz, stamp, "d435_link"))
        lidar.publish(make_cloud([[2., 0., 0.35]], stamp, BASE))
        graph.wait(lambda: len(output) == index and len(alerts) == index
                   and fused and fused[-1].header.stamp == stamp)
        assert output[-1].header.stamp == stamp
        points = read_xyz(fused[-1])
        assert np.any(points[:, 0] == 2.)
        low = points[np.isclose(points[:, 2], 0.08)]
        assert len(low) and np.all((low[:, 0] >= 0.299) & (low[:, 0] < 0.35))
        assert np.any(np.isclose(points[:, 2], 0.20)) == (index == 2)
    assert alerts == [False, True]


def _synthetic_depth(stamp):
    """Render a flat floor and an 8 cm box top at x=0.30..0.35 m in optical coordinates."""
    w, h, focal = 640, 480, 380.
    info = CameraInfo(width=w, height=h)
    info.k = [focal, 0., w / 2, 0., focal, h / 2, 0., 0., 1.]
    v, u = np.indices((h, w))
    rays = np.stack([(u - w / 2) / focal, (v - h / 2) / focal, np.ones_like(u)], axis=-1)
    mount = d435_transform(optical=True)
    dx, dy, dz = np.moveaxis(rays @ mount[:3, :3].T, -1, 0)
    cx, cy, cz = mount[:3, 3] + [0., 0., 0.77]
    top = (0.08 - cz) / dz
    x, y = cx + top * dx, cy + top * dy
    depth = np.where((x >= 0.30) & (x < 0.35) & (abs(y) < 0.1), top, -cz / dz)
    image = Image(height=h, width=w, step=2 * w, encoding="16UC1")
    image.data = np.rint(depth * 1000).astype("<u2").tobytes()
    image.header.frame_id = "camera_depth_optical_frame"
    image.header.stamp = stamp
    info.header = image.header
    return image, info


def test_image_waits_for_matching_info_and_stamped_torso_tf(graph):
    args = ["--ros-args", "--params-file", str(CONFIG / "d435_extrinsics.yaml")]
    node = graph.add(G1D435ObstacleNode, args=args)
    tf = TransformBroadcaster(graph.peer)
    frames = graph.publisher("/camera/depth/image_rect_raw", Image)
    infos = graph.publisher("/camera/depth/camera_info", CameraInfo)
    output = graph.capture("/g1/d435_obstacle_cloud")
    graph.wait(lambda: frames.get_subscription_count() and infos.get_subscription_count()
               and graph.peer.count_subscribers("/tf")
               and node.count_subscribers("/g1/d435_obstacle_cloud"))
    image, info = _synthetic_depth(graph.stamp())
    frames.publish(image)
    graph.wait(lambda: node._pending)
    assert not output
    infos.publish(info)
    graph.wait(lambda: node._infos)
    tf.sendTransform(pose("torso_link", image.header.stamp, z=0.77))
    graph.wait(lambda: output)
    assert output[0].header.frame_id == BASE
    assert output[0].header.stamp == image.header.stamp
    points = read_xyz(output[0])
    assert len(points) >= 4
    assert np.all((points[:, 0] > 0.299) & (points[:, 0] < 0.351))
    np.testing.assert_allclose(points[:, 2], 0.08, atol=0.001)


@pytest.mark.parametrize("angle", [5, 10])
def test_fusion_rejects_observed_ramp_leaked_by_lidar_cutoff(graph, angle):
    camera = graph.add(G1D435ObstacleNode, input_mode="pointcloud")
    graph.add(G1SensorFusionNode)
    raw = graph.publisher("/camera/depth/color/points")
    lidar = graph.publisher("/g1/obstacle_cloud")
    output = graph.capture("/g1/fused_obstacle_cloud")
    graph.wait(lambda: raw.get_subscription_count() and lidar.get_subscription_count()
               and camera.count_subscribers("/g1/d435_ground_cloud")
               and camera.count_subscribers("/g1/d435_obstacle_cloud"))
    x, y = np.meshgrid(np.arange(0.30, 1.81, 0.03), np.arange(-0.4, 0.4, 0.03))
    z = x * np.tan(np.deg2rad(angle))
    box = (abs(x - 1.1) < 0.08) & (abs(y) < 0.10)
    z[box] += 0.08
    scene = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
    leaked = scene[scene[:, 2] >= 0.14]
    assert len(leaked) > box.sum()
    stamp = graph.stamp()
    lidar.publish(make_cloud(leaked, stamp, BASE))
    raw.publish(make_cloud(scene, stamp, BASE))
    graph.wait(lambda: output)
    points = read_xyz(output[-1])
    assert len(points) > 0
    np.testing.assert_allclose(points[:, 2] - points[:, 0] * np.tan(np.deg2rad(angle)),
                               0.08, atol=1e-5)


def test_stvl_overlay_selects_only_fused_source_and_keeps_existing_layer(graph):
    base = CONFIG.parents[1] / "g1_nav_bringup/config/nav2_mppi_stvl_params.yaml"
    args = ["--ros-args", "--params-file", str(base),
            "--params-file", str(CONFIG / "stvl_fused_overlay.yaml")]
    node = Node("local_costmap", namespace="/local_costmap", cli_args=args,
                automatically_declare_parameters_from_overrides=True)
    graph.executor.add_node(node)
    stvl = node.get_parameters_by_prefix("stvl_layer")
    assert stvl["plugin"].value == "spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer"
    assert stvl["observation_sources"].value == "fused_obstacles"
    assert stvl["fused_obstacles.topic"].value == "/g1/fused_obstacle_cloud"
    assert stvl["fused_obstacles.min_obstacle_height"].value <= -0.4
    assert stvl["fused_obstacles.marking"].value and not stvl["fused_obstacles.clearing"].value
    assert stvl["voxel_decay"].value > 0


def test_depth_time_validation_tf_fallback_and_epoch_reset(graph):
    import tf2_ros

    node = graph.add(G1D435ObstacleNode, input_mode="pointcloud")
    stamp = graph.stamp()
    t = Time.from_msg(stamp)
    # Missing torso pose, unrelated frames, and extrapolation all fail closed.
    with pytest.raises(tf2_ros.TransformException):
        node._transform("d435_link", t)
    node._buffer.set_transform(pose("torso_link", stamp, z=0.77), "sim")
    with pytest.raises(tf2_ros.TransformException):
        node._transform("unknown_camera", t)
    np.testing.assert_allclose(node._transform("d435_link", t)[:3, 3],
                               [0.0576235, 0.01753, 1.19987])
    earlier = Time(nanoseconds=t.nanoseconds - 50_000_000).to_msg()
    node._buffer.set_transform(pose("d435_link", earlier, z=1.10), "sim")
    with pytest.raises(tf2_ros.ExtrapolationException):
        node._transform("d435_link", t)
    for bad in [Time().to_msg(), graph.stamp(10**9), graph.stamp(-10**9)]:
        node._enqueue(make_cloud([], bad, "d435_link"))
    assert not node._pending
    node._enqueue(make_cloud([], stamp, "d435_link"))
    assert node._pending
    node._last_now += 10**9
    node._now_ns()
    assert not node._pending
    assert not node._buffer.can_transform(BASE, "torso_link", t)


@pytest.mark.parametrize("pitch, height", [(-10, -0.18), (5, 0.18), (10, 0.18)])
def test_stamped_center_height_and_extended_ramp_reach_fusion(graph, pitch, height):
    camera = graph.add(G1D435ObstacleNode, input_mode="pointcloud")
    graph.add(G1SensorFusionNode)
    raw = graph.publisher("/camera/depth/color/points")
    lidar = graph.publisher("/g1/obstacle_cloud")
    output = graph.capture("/g1/fused_obstacle_cloud")
    ground = graph.capture("/g1/d435_ground_cloud")
    graph.wait(lambda: raw.get_subscription_count() and lidar.get_subscription_count()
               and camera.count_subscribers("/g1/d435_ground_cloud") == 2
               and camera.count_subscribers("/g1/d435_obstacle_cloud"))

    x, y = np.meshgrid(np.arange(0.30, 2.81, 0.03), np.arange(-0.4, 0.4, 0.03))
    slope = np.tan(np.deg2rad(pitch))
    box = (abs(x - 0.35) < 0.05) & (abs(y) < 0.1) & (pitch < 0)
    z = height + x * slope + 0.08 * box
    scene = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
    stamp = graph.stamp()
    ns = Time.from_msg(stamp).nanoseconds
    # The latest TF is outside the allowed fit offset. Only interpolation at
    # the measurement time gives the correct height for this first frame.
    for sign in (-1, 1):
        t = Time(nanoseconds=ns + sign * 50_000_000).to_msg()
        tf = pose("robot_center", t, z=0.726 + height + sign * 0.09)
        camera._buffer.set_transform(tf, "sim")
    raw.publish(make_cloud(scene, stamp, BASE))
    lidar.publish(make_cloud(scene[scene[:, 2] >= 0.14], stamp, BASE))
    graph.wait(lambda: output and ground)
    assert output[-1].header.stamp == ground[-1].header.stamp == stamp
    assert np.max(read_xyz(ground[-1])[:, 0]) > 2.7
    points = read_xyz(output[-1])
    if pitch < 0:
        assert len(points)
        np.testing.assert_allclose(points[:, 2] - points[:, 0] * slope - height, 0.08, atol=1e-5)
    else:
        assert not len(points)
