"""Unit tests for PCD I/O, FAST-LIO2 bridge, STVL ground filter, 3D ICP, and PCD->Nav2 map."""

import json
import math
import numpy as np
import pytest
import yaml

from g1_nav_localization import g1_pcd_to_nav2_map
from g1_nav_localization.fastlio_bridge_logic import FastLioOdomBridge, rpy_to_quat
from g1_nav_localization.ground_filter_logic import GroundFilterConfig, filter_obstacle_cloud_xyz
from g1_nav_localization.icp_3d_logic import (
    MapCloudIndex,
    global_yaw_relocalize,
    icp_register_3d,
    matrix_to_se2,
    se2_to_matrix,
)
from g1_nav_localization.pcd_io import load_pcd_xyz, save_pcd_xyz, voxel_downsample
from g1_nav_localization.pcd_map_logic import PcdToMapConfig, project_pcd_to_occupancy


def test_pcd_binary_and_ascii_roundtrip(tmp_path):
    pts = np.array([[1.0, 2.0, 0.5], [-0.5, 3.2, 1.1], [4.0, -1.0, 0.0]], dtype=np.float32)
    for binary in (True, False):
        p = tmp_path / f"cloud_{binary}.pcd"
        save_pcd_xyz(p, pts, binary=binary)
        loaded = load_pcd_xyz(p)
        assert loaded.shape == pts.shape
        assert np.allclose(loaded, pts, atol=1e-4)


def test_fastlio_bridge_anchors_origin_and_computes_body_twist():
    bridge = FastLioOdomBridge(
        base_to_lidar_xyz=(0.0, 0.0, 0.47),
        base_to_lidar_rpy=(math.pi, 0.0, 0.0),
        nominal_base_height_m=0.73,
        anchor_origin=True,
    )
    q_inv = rpy_to_quat(math.pi, 0.0, 0.0)
    r1 = bridge.update(10.0, (5.0, 2.0, 1.20), q_inv)
    assert r1 is not None
    (x1, y1, z1), _ = r1[0]
    assert (x1, y1, z1) == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)

    # Move +0.5 m forward in +X over 1.0 s -> vx > 0
    r2 = bridge.update(11.0, (5.5, 2.0, 1.20), q_inv)
    assert r2 is not None
    (x2, y2, _), _ = r2[0]
    assert x2 == pytest.approx(0.5, abs=1e-5)
    assert y2 == pytest.approx(0.0, abs=1e-5)
    assert r2[2].vx > 0.15


def test_ground_filter_strips_floor_ceiling_and_self_body():
    # Inverted Mid-360 at height 1.20m: floor is at z=+1.20, self-arm at (0.1, 0.2, 0.3), wall at (2.0, 0.0, 0.4)
    pts = np.array([
        [1.5, 0.0, 1.20],   # floor -> after flip+1.20 => z=0.00 (stripped)
        [1.5, 0.0, -0.80],  # ceiling -> z=2.00 (stripped)
        [0.1, 0.2, 0.40],   # self-body -> z=0.80, inside self box (stripped)
        [2.0, 0.0, 0.40],   # real wall -> z=0.80, r=2.0 (kept!)
    ], dtype=np.float32)
    out = filter_obstacle_cloud_xyz(
        pts, GroundFilterConfig(), sensor_height_m=1.20, invert_roll_pi=True, pitch_rad=0.0
    )
    assert len(out) == 1
    assert out[0, 0] == pytest.approx(2.0, abs=1e-4)
    assert out[0, 2] == pytest.approx(0.80, abs=1e-4)


def test_icp_3d_converges_on_l_shaped_room_and_relocalizes():
    # Build dense L-shaped 3D wall map
    xs = np.linspace(0.0, 6.0, 120)
    ys = np.linspace(0.0, 5.0, 100)
    zs = np.array([0.4, 0.8, 1.2])
    wall1 = np.array([(x, 0.0, z) for x in xs for z in zs])
    wall2 = np.array([(0.0, y, z) for y in ys for z in zs])
    wall3 = np.array([(6.0, y, z) for y in ys for z in zs])
    map_pts = np.vstack([wall1, wall2, wall3])
    idx = MapCloudIndex(map_pts)

    # True robot pose in map: (x=1.5, y=1.2, yaw=0.25)
    T_true = se2_to_matrix(1.5, 1.2, 0.25)
    T_inv = np.linalg.inv(T_true)
    scan_in_base = (map_pts[::2] @ T_inv[:3, :3].T) + T_inv[:3, 3]

    # Perturbed initial guess (off by 0.25m and 12 deg)
    T_guess = se2_to_matrix(1.75, 1.0, 0.45)
    res = icp_register_3d(scan_in_base, idx, T_guess, max_correspondence_dist=1.5, max_iterations=50)
    assert res.converged
    ex, ey, eyaw = matrix_to_se2(res.transform_4x4)
    assert ex == pytest.approx(1.5, abs=0.04)
    assert ey == pytest.approx(1.2, abs=0.04)
    assert eyaw == pytest.approx(0.25, abs=0.03)

    # Global multi-yaw relocalization recovers even from 30 deg yaw error
    reloc = global_yaw_relocalize(scan_in_base, idx, 1.6, 1.1, 0.25 + math.radians(30.0))
    assert reloc.converged
    rx, ry, ryaw = matrix_to_se2(reloc.transform_4x4)
    assert rx == pytest.approx(1.5, abs=0.05)
    assert ry == pytest.approx(1.2, abs=0.05)
    assert ryaw == pytest.approx(0.25, abs=0.04)


def test_pcd_to_nav2_map_cli_generates_valid_yaml_and_pgm(tmp_path, capsys):
    # Synthetic room floor (z=0) + 4 walls (z=0.5, 0.9) + 1 isolated dust point
    floor = [(x, y, 0.0) for x in np.linspace(0.2, 3.8, 30) for y in np.linspace(0.2, 3.8, 30)]
    walls = []
    for t in np.linspace(0.0, 4.0, 80):
        for z in (0.5, 0.9):
            walls.extend([(t, 0.0, z), (t, 4.0, z), (0.0, t, z), (4.0, t, z)])
    dust = [(2.0, 2.0, 0.7)]
    pcd_path = tmp_path / "room.pcd"
    save_pcd_xyz(pcd_path, np.array(floor + walls + dust, dtype=np.float32))

    out_dir = tmp_path / "nav2_map"
    rc = g1_pcd_to_nav2_map.main(["--pcd", str(pcd_path), "--output-dir", str(out_dir)])
    assert rc == 0
    report = json.loads(capsys.readouterr().out)
    assert report["occupied_cells"] > 50
    assert (out_dir / "map.pgm").is_file()
    meta = yaml.safe_load((out_dir / "map.yaml").read_text())
    assert meta["image"] == "map.pgm"
    assert meta["resolution"] == 0.05


def test_icp_rejects_poor_rmse_above_ceiling():
    xs = np.linspace(0.0, 5.0, 60)
    map_pts = np.vstack([
        np.array([(x, 0.0, 0.8) for x in xs]),
        np.array([(0.0, y, 0.8) for y in xs]),
    ])
    idx = MapCloudIndex(map_pts)
    # Heavily noisy scan (0.35m jitter) should fail strict max_rmse_m=0.10
    rng = np.random.default_rng(42)
    noisy_scan = map_pts + rng.uniform(-0.35, 0.35, size=map_pts.shape)
    res = icp_register_3d(noisy_scan, idx, se2_to_matrix(0.0, 0.0, 0.0), max_rmse_m=0.10)
    assert not res.converged
    assert res.reject_reason == "rmse_exceeds_limit"


def test_icp_detects_corridor_degeneracy_and_locks_longitudinal_drift():
    # Featureless long straight corridor: two parallel walls at y=0 and y=3 (no end walls!)
    xs = np.linspace(0.0, 12.0, 140)
    zs = np.array([0.5, 1.0])
    map_pts = np.vstack([
        np.array([(x, 0.0, z) for x in xs for z in zs]),
        np.array([(x, 3.0, z) for x in xs for z in zs]),
    ])
    idx = MapCloudIndex(map_pts)

    # Robot truly at (x=5.0, y=1.5, yaw=0.0) sees walls between x in [2, 8]
    sub = map_pts[(map_pts[:, 0] >= 2.0) & (map_pts[:, 0] <= 8.0)]
    scan_base = sub - np.array([5.0, 1.5, 0.0])

    # Initial guess has lateral y error (+0.20m) AND longitudinal x offset (5.30m)
    res = icp_register_3d(
        scan_base, idx, se2_to_matrix(5.30, 1.70, 0.0),
        max_correspondence_dist=0.8,
        project_degenerate_updates=True,
    )
    assert res.degenerate is True
    assert res.condition_number > 35.0
    ex, ey, _ = matrix_to_se2(res.transform_4x4)
    # Lateral y error MUST be corrected accurately to ~1.50m
    assert ey == pytest.approx(1.50, abs=0.03)
    # Longitudinal x MUST stay locked near initial 5.30m (no unconstrained corridor sliding!)
    assert ex == pytest.approx(5.30, abs=0.03)


def test_360_relocalization_recovers_from_150_deg_yaw_error():
    xs = np.linspace(0.0, 6.0, 100)
    ys = np.linspace(0.0, 5.0, 85)
    zs = np.array([0.5, 1.0])
    map_pts = np.vstack([
        np.array([(x, 0.0, z) for x in xs for z in zs]),
        np.array([(0.0, y, z) for y in ys for z in zs]),
        np.array([(6.0, y, z) for y in ys for z in zs]),
        np.array([(x, 5.0, z) for x in xs[:50] for z in zs]),
    ])
    idx = MapCloudIndex(map_pts)
    T_true = se2_to_matrix(2.0, 2.0, 0.30)
    T_inv = np.linalg.inv(T_true)
    scan_base = (map_pts[::3] @ T_inv[:3, :3].T) + T_inv[:3, 3]

    # Start 150 degrees off in yaw (nearly backwards!)
    reloc = global_yaw_relocalize(scan_base, idx, 2.1, 1.9, 0.30 + math.radians(150.0))
    assert reloc.converged
    rx, ry, ryaw = matrix_to_se2(reloc.transform_4x4)
    assert rx == pytest.approx(2.0, abs=0.05)
    assert ry == pytest.approx(2.0, abs=0.05)
    dyaw = abs(math.atan2(math.sin(ryaw - 0.30), math.cos(ryaw - 0.30)))
    assert dyaw < 0.05


def test_pcd_raycasting_clears_interior_room_and_preserves_unknown_behind_walls():
    # Closed 4m x 4m room with sparse floor ring + a separate unvisited exterior point at x=6.0
    walls = []
    for t in np.linspace(0.0, 4.0, 80):
        for z in (0.4, 0.9):
            walls.extend([(t, 0.0, z), (t, 4.0, z), (0.0, t, z), (4.0, t, z)])
    # Only a few floor points at center so raycasting must do the clearing!
    floor = [(2.0, 2.0, 0.0), (2.2, 2.0, 0.0), (1.8, 2.0, 0.0), (2.0, 2.2, 0.0)]
    far_point = [(6.5, 2.0, 0.5)]  # expands bounding box past x=4.0 wall
    pts = np.array(walls + floor + far_point, dtype=np.float32)

    pgm, meta = project_pcd_to_occupancy(pts, PcdToMapConfig(enable_free_space_raycasting=True), viewpoints_xy=[(2.0, 2.0)])
    # Map grid (unflipped): check interior (x=1.0, y=1.0) is FREE (254) and behind-wall (x=5.2, y=2.0) is UNKNOWN (205)!
    grid = np.flipud(pgm)
    ox, oy, _ = meta["origin"]
    res = meta["resolution"]
    ix_in, iy_in = int((1.0 - ox) / res), int((1.0 - oy) / res)
    ix_out, iy_out = int((5.2 - ox) / res), int((2.0 - oy) / res)
    assert grid[iy_in, ix_in] == 254, "Interior room cell should be raycast-cleared to FREE (254)"
    assert grid[iy_out, ix_out] == 205, "Cell behind wall must remain UNKNOWN (205)"


def test_localizer_node_rejects_update_when_odom_tf_missing(tmp_path):
    import rclpy
    from g1_nav_localization.g1_3d_localizer import G13DLocalizerNode

    pcd = tmp_path / "m.pcd"
    xs = np.linspace(0.0, 4.0, 40)
    pts = np.vstack([[(x, 0.0, 0.8) for x in xs], [(0.0, x, 0.8) for x in xs]]).astype(np.float32)
    save_pcd_xyz(pcd, pts)

    rclpy.init(args=["--ros-args", "-p", f"pcd_path:={pcd}"])
    loc = G13DLocalizerNode()
    statuses = []
    loc._publish_status = lambda payload: statuses.append(payload)
    try:
        loc._latest_scan_pts = pts.astype(np.float64)
        loc._scan_stamp = loc.get_clock().now()
        loc._health.scan = loc._scan_stamp.nanoseconds
        from unittest.mock import Mock
        loc._tf_broadcaster = Mock()
        before_T = loc._T_map_odom.copy()
        # No TF broadcaster is running -> _lookup_odom_to_base() MUST return None
        assert loc._lookup_odom_to_base(loc._scan_stamp) is None
        loc._run_icp_step()
        assert np.allclose(loc._T_map_odom, before_T)
        loc._tf_broadcaster.sendTransform.assert_not_called()
        assert statuses[0]["state"] == "LOST"
        assert len(statuses) == 1
        assert statuses[0]["tf_valid"] is False
        assert statuses[0]["reject_reason"] == "missing_odom_base_tf"
    finally:
        loc.destroy_node()
        rclpy.shutdown()


def test_live_alignment_loss_and_reacquisition(tmp_path):
    from unittest.mock import Mock
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from g1_nav_localization.g1_3d_localizer import G13DLocalizerNode

    pcd = tmp_path / "cloud.pcd"
    pts = np.random.default_rng(42).uniform(-3, 3, size=(1200, 3)).astype(np.float32)
    save_pcd_xyz(pcd, pts)
    rclpy.init(args=["--ros-args", "-p", f"pcd_path:={pcd}"])
    loc = G13DLocalizerNode()
    loc._tf_broadcaster = Mock()
    statuses = []
    loc._publish_status = statuses.append

    def feed(x):
        tf = TransformStamped()
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_footprint"
        tf.transform.rotation.w = 1.
        tf.transform.translation.x = x
        stamp = loc.get_clock().now()
        tf.header.stamp = stamp.to_msg()
        loc._tf_buffer.set_transform(tf, "test")
        loc._scan_stamp = stamp
        loc._health.scan = stamp.nanoseconds
        loc._latest_scan_pts = loc._map_pts.copy()

    try:
        feed(0.)
        loc._run_icp_step()
        assert statuses[-1]["state"] == "TRACKING"
        loc._tf_broadcaster.sendTransform.assert_called_once()
        loc._run_icp_step()
        assert len(statuses) == 1
        feed(2.)
        loc._publish_tf()
        assert statuses[-1]["state"] == "LOST"
        assert statuses[-1]["reject_reason"] == "odom_jump"
        loc._tf_broadcaster.sendTransform.assert_called_once()
        feed(0.)
        loc._publish_tf()
        feed(0.)
        loc._run_icp_step()
        assert statuses[-1]["state"] == "TRACKING"
    finally:
        loc.destroy_node()
        rclpy.shutdown()
