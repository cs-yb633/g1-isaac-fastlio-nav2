import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer

from g1_nav_localization.fastlio_bridge_logic import FastLioOdomBridge, rpy_to_quat
from g1_nav_localization.health import LocalizationHealth
from g1_nav_localization.g1_3d_localizer import G13DLocalizerNode
from g1_nav_localization.g1_pointcloud_ground_filter import G1PointCloudGroundFilterNode


def test_imu_lidar_composition_and_invalid_samples():
    bridge = FastLioOdomBridge(
        anchor_origin=False, base_to_lidar_xyz=(1, 0, 0), base_to_lidar_rpy=(0, 0, 0),
        imu_to_lidar_xyz=(0.2, 0, 0.1), imu_to_lidar_rotation=(0,-1,0, 1,0,0, 0,0,1),
    )
    args = (1., (2., 3., 0.), rpy_to_quat(0, 0, math.pi / 2))
    planar, residual, _ = bridge.update(*args)
    np.testing.assert_allclose(planar[0], (3., 3.2, 0.))
    assert residual[0][2] == pytest.approx(0.1)
    assert bridge.update(*args) is None
    with pytest.raises(ValueError):
        FastLioOdomBridge(imu_to_lidar_rotation=[0.] * 9)


def test_tracking_failure_expiry_and_recovery():
    h = LocalizationHealth(.5, .35, 1.5)
    t = 10**10
    assert h.status(t, t)["state"] == "UNINITIALIZED"
    h.scan = t
    assert h.status(t, t)["state"] == "LOCALIZING"
    h.success = t
    assert h.status(t, t)["state"] == "TRACKING"
    h.failed = "jump"
    assert h.status(t, t)["state"] == "DEGRADED"
    assert not h.status(t, t - 400_000_000)["localized"]
    assert not h.status(t, t)["localized"]
    h.scan = h.success = t + 1
    h.failed = ""
    assert h.status(t+1, t)["localized"]
    h.scan = t + 2_000_000_000
    assert h.status(h.scan, h.scan)["state"] == "LOST"
    assert not h.fresh_scan(t, t + 1)
    assert not h.fresh_scan(t, t - 500_000_001)


def test_cloud_and_icp_use_interpolated_tf_not_latest():
    buf = Buffer()
    for sec in (1, 3):
        tf = TransformStamped()
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_footprint"
        tf.header.stamp.sec = sec
        tf.transform.rotation.w = 1.
        tf.transform.translation.x = float(sec)
        buf.set_transform(tf, "test")
    n = SimpleNamespace(_tf_buffer=buf, _odom_frame="odom", _base_frame="base_footprint")
    stamp = Time(seconds=2)
    assert G13DLocalizerNode._lookup_odom_to_base(n, stamp)[0, 3] == pytest.approx(2.)
    assert G13DLocalizerNode._lookup_odom_to_base(n, Time(seconds=4)) is None
    from collections import deque
    msg = SimpleNamespace(header=SimpleNamespace(frame_id="base_footprint"))
    cloud = SimpleNamespace(_buffer=buf, _output_frame="odom", _pending=deque([(stamp, msg)]),
                            _publish_cloud=Mock(), get_clock=lambda: SimpleNamespace(now=lambda: stamp))
    G1PointCloudGroundFilterNode._filter_ready(cloud)
    assert cloud._publish_cloud.call_args.args[1].translation.x == pytest.approx(2.)


def test_bridge_loads_shared_ros_config():
    import rclpy
    from pathlib import Path
    from g1_nav_localization.g1_fastlio_odom_bridge import G1FastLioOdomBridgeNode
    cfg = Path(__file__).resolve().parents[2] / "g1_nav_bringup/config/fast_lio_mid360.yaml"
    rclpy.init(args=["--ros-args", "--params-file", str(cfg)])
    try:
        node = G1FastLioOdomBridgeNode()
        assert node.get_parameter("mapping.extrinsic_T").value[0] == pytest.approx(-.011)
        node.destroy_node()
    finally:
        rclpy.shutdown()
