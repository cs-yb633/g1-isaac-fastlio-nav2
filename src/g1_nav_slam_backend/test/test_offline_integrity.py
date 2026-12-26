"""Check old on-disk recordings independently of the current writer's input guards."""

import json
import zlib

import numpy as np
import pytest

from g1_nav_localization.pcd_io import load_pcd_xyz, save_pcd_xyz
from g1_nav_slam_backend import g1_offline_pgo
from g1_nav_slam_backend.keyframe_store import Keyframe, KeyframeStore
from g1_nav_slam_backend.pose_graph_optimizer import export_trajectory_csv, rebuild_global_pcd


def _record(tmp_path):
    store = KeyframeStore(tmp_path / "keyframes")
    for i in range(3):
        store.append(Keyframe(i, np.array([i - 1., 0., 0.]), 1.2,
                              np.array([[0., 0., 0.], [2., 1., -0.2]])))
    return store.directory


def _replay(directory, output):
    return g1_offline_pgo.main(["--keyframes", str(directory), "--output-dir", str(output)])


@pytest.mark.parametrize("index, changes", [
    (0, {"pose": [4.01e24, 0., 0.]}),
    (1, {"pose": [0., -1000.001, 0.]}),
    (2, {"z": 1000.001}),
    (0, {"stamp_sec": -1.}),
    (0, {"id": False}),
    (1, {"pose": [True, 0., 0.]}),
    (1, {"z": "1.2"}),
])
def test_invalid_persisted_metadata_aborts_before_replacing_outputs(
        tmp_path, capsys, index, changes):
    directory = _record(tmp_path)
    output = tmp_path / "maps"
    assert _replay(directory, output) == 0
    previous = {path: path.read_bytes() for path in output.iterdir()}
    path = directory / f"{index:08d}" / "pose.json"
    data = json.loads(path.read_text())
    path.write_text(json.dumps({**data, **changes}))
    assert _replay(directory, output) == 2
    assert str(path.parent) in capsys.readouterr().err
    assert {p: p.read_bytes() for p in output.iterdir()} == previous


@pytest.mark.parametrize("axis", range(3))
def test_outlier_in_old_cloud_with_matching_checksum_is_rejected(tmp_path, capsys, axis):
    directory = _record(tmp_path)
    cloud = directory / "00000001" / "cloud.pcd"
    points = load_pcd_xyz(cloud)
    points[1, axis] = -4.01e24
    save_pcd_xyz(cloud, points)
    meta = cloud.with_name("pose.json")
    data = json.loads(meta.read_text())
    data["crc32"] = zlib.crc32(points.astype("<f4").tobytes())
    meta.write_text(json.dumps(data))

    output = tmp_path / "maps"
    assert _replay(directory, output) == 2
    assert str(cloud) in capsys.readouterr().err
    assert not output.exists()


@pytest.mark.parametrize("before, after", [
    (b"WIDTH 2", b"WIDTH 1"),
    (b"POINTS 2", b"POINTS 3"),
    (b"POINTS 2", b"POINTS 4\nPOINTS 2"),
    (b"COUNT 1 1 1", b"COUNT 0 0 0"),
    (None, b"extra"),
])
def test_malformed_cloud_layout_cannot_hide_behind_valid_xyz_crc(tmp_path, capsys, before, after):
    directory = _record(tmp_path)
    cloud = directory / "00000002" / "cloud.pcd"
    raw = cloud.read_bytes()
    cloud.write_bytes(raw + after if before is None else raw.replace(before, after))
    assert _replay(directory, tmp_path / "maps") == 2
    assert str(cloud) in capsys.readouterr().err
    assert not (tmp_path / "maps").exists()


@pytest.mark.parametrize("pose, z, points", [
    ([4.01e24, 0., 0.], 0., [[0., 0., 0.]]),
    ([0., 0., 0.], -1001., [[0., 0., 0.]]),
    ([0., 0., 0.], 0., [[0., 1001., 0.]]),
])
def test_out_of_range_frame_never_committed(tmp_path, pose, z, points):
    store = KeyframeStore(tmp_path)
    with pytest.raises(ValueError):
        store.append(Keyframe(1., np.asarray(pose), z, np.asarray(points)))
    assert not store and not list(tmp_path.iterdir())


def test_axis_limits_are_inclusive_and_checked_again_after_transform(tmp_path):
    directory = tmp_path / "keyframes"
    store = KeyframeStore(directory)
    # Zero is a valid starting time for existing synthetic recordings.
    store.append(Keyframe(0., np.array([1000., -1000., 0.]), 1000., np.zeros((1, 3))))
    output = tmp_path / "maps"
    assert _replay(directory, output) == 0
    np.testing.assert_array_equal(load_pcd_xyz(output / "map_3d_pgo.pcd"), [[1000., -1000., 1000.]])
    store.append(Keyframe(1., np.array([999., 0., 0.]), 0., np.array([[2., 0., 0.]])))
    assert _replay(directory, tmp_path / "unsafe") == 2
    assert not (tmp_path / "unsafe").exists()


def test_optimized_xy_cannot_escape_map_bounds(tmp_path):
    store = KeyframeStore(_record(tmp_path))
    poses = store.poses
    poses[-1, 0] = -4.01e24
    with pytest.raises(ValueError):
        rebuild_global_pcd(store, poses, voxel_size=0.)
    with pytest.raises(ValueError):
        export_trajectory_csv(tmp_path / "trajectory.csv", store, poses)
    assert not (tmp_path / "trajectory.csv").exists()
