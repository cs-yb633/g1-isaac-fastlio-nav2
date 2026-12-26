"""ROS 2 topic/service round trip, replay and direct Nav2 raycasting."""

import csv
import json
import math
from time import monotonic

from nav_msgs.msg import Odometry, Path
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from g1_nav_localization import g1_pcd_to_nav2_map
from g1_nav_localization.pcd_io import load_pcd_xyz, pack_xyz_pointcloud2
from g1_nav_slam_backend import g1_offline_pgo
from g1_nav_slam_backend.g1_pgo_node import G1PgoNode
from g1_nav_slam_backend.keyframe_store import Keyframe, KeyframeStore


def _room():
    points = []
    for z in (0.35, 0.8, 1.25):
        points.extend((x, y, z) for x in np.linspace(-2, 9, 181) for y in (-1.4, 7.5))
        points.extend((x, y, z) for y in np.linspace(-1.4, 7.5, 150) for x in (-2., 9.))
    points.extend((x, y, 0.) for x in np.arange(-1, 8, 0.6) for y in (0., 3.))
    return np.array(points)


def _messages(room, sec, x, y, drift=0., yaw=0.):
    # A non-level body tests roll and pitch compensation before planar optimization.
    rotation = Rotation.from_euler("xyz", [0.13, -0.06, yaw])
    odom = Odometry()
    odom.header.stamp.sec = sec
    odom.header.frame_id = "camera_init"
    odom.child_frame_id = "body"
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    p.x, p.y, p.z = float(x + drift), float(y), 1.2
    q.x, q.y, q.z, q.w = map(float, rotation.as_quat())
    scan = rotation.inv().apply(room - [x, y, p.z])
    cloud = PointCloud2()
    cloud.header.stamp.sec = sec
    cloud.header.stamp.nanosec = 10000000
    cloud.header.frame_id = "body"
    cloud.height = 1
    cloud.fields = [
        PointField(name=axis, offset=4 * k, datatype=PointField.FLOAT32, count=1)
        for k, axis in enumerate("xyz")
    ]
    cloud.data, cloud.width = pack_xyz_pointcloud2(scan)
    cloud.point_step = 12
    cloud.row_step = 12 * cloud.width
    return odom, cloud


def _wait(executor, predicate, timeout=8.):
    deadline = monotonic() + timeout
    while not predicate():
        assert monotonic() < deadline, "Timed out waiting for ROS graph or PGO output"
        executor.spin_once(timeout_sec=0.05)


def _run_online(output):
    room = _room()
    rclpy.init(args=["--ros-args", "-p", f"output_dir:={output}"])
    node = G1PgoNode()
    client = Node("pgo_simulation")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(client)
    odom_pub = client.create_publisher(Odometry, "/Odometry", 10)
    cloud_pub = client.create_publisher(PointCloud2, "/cloud_registered_body", 10)
    paths, statuses = [], []
    client.create_subscription(Path, "/g1/pgo_path", paths.append, 10)
    client.create_subscription(String, "/g1/pgo_status", lambda s: statuses.append(json.loads(s.data)), 10)
    service = client.create_client(Trigger, "/g1/pgo/optimize_and_save")

    def save():
        future = service.call_async(Trigger.Request())
        _wait(executor, future.done)
        return future.result()

    def publish(odom, cloud):
        cloud_pub.publish(cloud)
        odom_pub.publish(odom)

    try:
        _wait(executor, lambda: service.service_is_ready() and odom_pub.get_subscription_count()
              and cloud_pub.get_subscription_count() and statuses)
        assert not save().success
        odom, cloud = _messages(room, 1, 0, 0)
        cloud.header.stamp.sec = 2  # outside sync window
        publish(odom, cloud)
        odom, cloud = _messages(room, 3, 0, 0)
        cloud.header.frame_id = "camera_init"  # global cloud, not a local scan
        publish(odom, cloud)

        route = ([(x, 0) for x in (0, 1.5, 3, 4.5, 6)]
                 + [(6, y) for y in (1.5, 3, 4.5, 6)]
                 + [(x, 6) for x in (4.5, 3, 1.5, 0)]
                 + [(0, y) for y in (4, 2, 0)])
        for i, (x, y) in enumerate(route):
            yaw = math.radians(150) if i == 15 else 0.
            publish(*_messages(room, 10 + 2 * i, x, y, drift=i * 0.04, yaw=yaw))
            _wait(executor, lambda: paths and len(paths[-1].poses) >= i + 1)
            if i == 0:
                publish(*_messages(room, 11, 0.05, 0))  # below keyframe threshold
        _wait(executor, lambda: statuses[-1]["keyframes"] == len(route))
        assert statuses[-1]["invalid_pairs"] == 1
        assert statuses[-1]["dropped_pairs"] == 0
        assert statuses[-1]["accepted_loops"] == 1
        assert not statuses[-1]["error"]
        assert paths[-1].header.frame_id == "map"
        assert abs(paths[-1].poses[-1].pose.position.x) < 0.05
        result = save()
        assert result.success, result.message
        return json.loads(result.message)
    finally:
        executor.shutdown()
        client.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def test_online_replay_and_nav2_trajectory(tmp_path, capsys):
    online, replay = tmp_path / "online", tmp_path / "offline"
    report = _run_online(online)
    assert report.pop("output_dir") == str(online)
    assert report["keyframes"] == 16 and report["converged"]
    assert report["accepted_loops"] == 1 and report["rejected_loops"] == 0
    assert report["before"]["translation_rmse_m"] == pytest.approx(0.6, abs=0.01)
    assert report["after"]["translation_rmse_m"] < 0.05
    assert report["iterations"] > 0
    assert report == json.loads((online / "pgo_report.json").read_text())

    capsys.readouterr()
    assert g1_offline_pgo.main([
        "--keyframes", str(online / "keyframes"), "--output-dir", str(replay),
    ]) == 0
    assert json.loads(capsys.readouterr().out) == report
    assert json.loads((replay / "pgo_report.json").read_text()) == report
    trajectory = replay / "trajectory_pgo.csv"
    assert trajectory.read_bytes() == (online / trajectory.name).read_bytes()
    with trajectory.open() as csv_file:
        rows = list(csv.DictReader(csv_file))
    assert len(rows) == 16
    assert float(rows[-1]["stamp_sec"]) == pytest.approx(40.01)
    assert float(rows[-1]["yaw"]) == pytest.approx(math.radians(150), abs=0.002)
    assert float(rows[-1]["z"]) == pytest.approx(1.2)
    pcd = replay / "map_3d_pgo.pcd"
    assert pcd.read_bytes() == (online / pcd.name).read_bytes()
    points = load_pcd_xyz(pcd)
    assert len(points) == report["map_points"]
    assert np.min(points[:, 2]) == pytest.approx(0., abs=1e-5)
    assert np.max(points[:, 2]) == pytest.approx(1.25, abs=1e-5)

    nav = tmp_path / "nav2"
    assert g1_pcd_to_nav2_map.main([
        "--pcd", str(pcd), "--trajectory", str(trajectory), "--output-dir", str(nav),
    ]) == 0
    grid = json.loads(capsys.readouterr().out)
    assert grid["raycast_viewpoints"] == len(rows)
    assert grid["occupied_cells"] > 100 and grid["free_cells"] > 1000
    assert yaml.safe_load((nav / "map.yaml").read_text())["image"] == "map.pgm"
    assert (nav / "map.pgm").read_bytes().startswith(b"P5\n")


def test_replay_missing_empty_and_no_revisit(tmp_path, capsys):
    folder = tmp_path / "keyframes"
    args = ["--keyframes", str(folder), "--output-dir", str(tmp_path / "maps"), "--kernel", "cauchy"]
    assert g1_offline_pgo.main(args) == 2
    assert not folder.exists()
    store = KeyframeStore(folder)
    assert g1_offline_pgo.main(args) == 2
    assert not (tmp_path / "maps").exists()
    store.append(Keyframe(0., np.zeros(3), 0., _room()))
    assert g1_offline_pgo.main(args) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["before"] is None and report["after"] is None
    assert report["config"]["kernel"] == "cauchy"
    assert report["accepted_loops"] == report["rejected_loops"] == 0


def test_export_snapshot_excludes_frames_recorded_later(tmp_path):
    from g1_nav_slam_backend.backend import LoopClosureBackend, PgoConfig

    store = KeyframeStore(tmp_path / "keyframes")
    backend = LoopClosureBackend(store, PgoConfig())
    for i in range(2):
        frame = Keyframe(float(i), np.array([i, 0., 0.]), 0., _room())
        store.append(frame)
        backend.process(frame)
        if i == 0:
            snapshot = backend.snapshot()
    assert snapshot.save(tmp_path)["keyframes"] == 1
    assert len((tmp_path / "trajectory_pgo.csv").read_text().splitlines()) == 2
    with pytest.raises(TypeError):
        snapshot.store.append(frame)
    np.testing.assert_allclose(backend.path_poses(), store.poses)
    assert backend.snapshot().save(tmp_path)["keyframes"] == 2


def test_reject_bad_fastlio_pairs_before_anchoring(tmp_path):
    room = _room()
    rclpy.init(args=["--ros-args", "-p", f"output_dir:={tmp_path}"])
    node = G1PgoNode()
    try:
        def consume(odom, cloud):
            node._enqueue(odom, cloud)
            node._worker.submit(lambda: None).result()  # drain the recording queue
            assert not node._fatal

        for axis, value in (("x", 4.01e24), ("y", -1000.01), ("z", 1000.01), ("x", math.nan)):
            odom, cloud = _messages(room, 1, 0., 0.)
            setattr(odom.pose.pose.position, axis, value)
            consume(odom, cloud)
        consume(*_messages(room, 0, 0., 0.))  # odometry at zero, cloud at 10 ms
        odom, cloud = _messages(room, 0, 0., 0.)
        odom.header.stamp.nanosec, cloud.header.stamp.nanosec = 10000000, 0
        consume(odom, cloud)
        assert node._invalid == 6 and not node._backend.store

        # A position at the limit can still produce a corrupt local scan.
        # Reject the pair without latching a storage failure or consuming the stamp.
        consume(*_messages(room, 1, 1000., 0.))
        assert node._invalid == 7 and not node._backend.store
        consume(*_messages(room + [990., 0., 0.], 1, 1000., 0.))
        odom, cloud = _messages(room, 1, 0., 0.)
        cloud.header.stamp.nanosec += 10000000  # newer cloud, duplicate odometry
        consume(odom, cloud)
        assert node._invalid == 8
        np.testing.assert_allclose(node._backend.store.poses, [[1000., 0., 0.]], atol=1e-8)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_inverted_world_and_padded_organized_cloud(tmp_path):
    room = _room()
    odom, cloud = _messages(room, 1, 1., 2., yaw=0.4)
    # Invert the reference world while leaving all body-frame returns unchanged.
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    flip = Rotation.from_euler("x", math.pi)
    p.y, p.z = -p.y, -p.z
    rotation = flip * Rotation.from_quat([q.x, q.y, q.z, q.w])
    q.x, q.y, q.z, q.w = map(float, rotation.as_quat())
    cloud.height = 2
    cloud.width //= 2
    cloud.row_step = cloud.width * cloud.point_step + 4
    data = bytes(cloud.data)
    half = len(data) // 2
    cloud.data = data[:half] + b"pad!" + data[half:] + b"pad!"
    rclpy.init(args=["--ros-args", "-p", f"output_dir:={tmp_path}",
                     "-p", f"world_to_level_rpy:=[{math.pi}, 0.0, 0.0]"])
    node = G1PgoNode()
    try:
        frame = node._extract(odom, cloud)
        np.testing.assert_allclose(frame.pose, [1., 2., 0.4], atol=1e-8)
        assert frame.z == pytest.approx(1.2)
        np.testing.assert_allclose([frame.points[:, 2].min(), frame.points[:, 2].max()],
                                   [-1.2, 0.05], atol=1e-5)
    finally:
        node.destroy_node()
        rclpy.shutdown()
