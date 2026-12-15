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
