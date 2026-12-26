"""Motion thresholds and persisted keyframe integrity."""

import math

import numpy as np
import pytest

from g1_nav_slam_backend import keyframe_store
from g1_nav_slam_backend.keyframe_store import Keyframe, KeyframeStore, is_keyframe


def _frame(t):
    return Keyframe(t, np.array([t, 1., 0.02]), 1.25, np.array([[1., 2., t], [0., -3., 1.]]))


def test_keyframe_motion_thresholds_and_yaw_wrap():
    start = np.array([0., 0., math.pi - 0.01])
    assert is_keyframe(None, start, 0.5, 0.2)
    assert not is_keyframe(start, [0., 0.49, -math.pi + 0.01], 0.5, 0.2)
    assert is_keyframe(start, [0.3, 0.4, start[2]], 0.5, 0.2)
    assert is_keyframe(start, [0., 0., -math.pi + 0.2], 0.5, 0.2)
    with pytest.raises(ValueError):
        is_keyframe(start, start, -1., 0.2)


def test_reopen_append_and_read_poses_without_loading_clouds(tmp_path, monkeypatch):
    store = KeyframeStore(tmp_path / "keyframes")
    assert store.poses.shape == (0, 3)
    frame = _frame(0.25)
    store.append(frame)
    frame.pose[0] = 100.
    with monkeypatch.context() as patch:
        patch.setattr(keyframe_store, "load_pcd_xyz", lambda _: pytest.fail("unexpected PCD read"))
        store = KeyframeStore(store.directory)
        store.append(_frame(0.5))
        assert store.metadata[-1].z == 1.25
        assert store.poses[0, 0] == 0.25
        store.poses[0, 0] = 99.
        assert store.poses[0, 0] == 0.25
    assert [f.stamp_sec for f in store] == [0.25, 0.5]
    assert store[-1].points.dtype == np.float32
    np.testing.assert_allclose(store[-1].points, _frame(0.5).points)
    np.testing.assert_allclose(store[:1][0].pose, _frame(0.25).pose)
    with pytest.raises(IndexError):
        store[2]


def test_interrupted_write_and_stale_writer_never_overwrite(tmp_path, monkeypatch):
    store = KeyframeStore(tmp_path)
    other = KeyframeStore(tmp_path)
    with monkeypatch.context() as patch:
        def fail(path, points, binary):
            path.write_bytes(b"partial")
            raise OSError("disk full")

        patch.setattr(keyframe_store, "save_pcd_xyz", fail)
        with pytest.raises(OSError, match="disk full"):
            store.append(_frame(0.))
    assert not store and not list(tmp_path.iterdir())
    (tmp_path / ".writing-interrupted").mkdir()
    store.append(_frame(1.))
    with pytest.raises(FileExistsError):
        other.append(_frame(2.))
    with pytest.raises(ValueError, match="timestamps"):
        store.append(_frame(1.))
    assert [f.stamp_sec for f in KeyframeStore(tmp_path)] == [1.]


@pytest.mark.parametrize("points", [np.empty((0, 3)), np.zeros((2, 4)), [[np.nan, 1., 2.]]])
def test_invalid_cloud_never_committed(tmp_path, points):
    store = KeyframeStore(tmp_path)
    with pytest.raises(ValueError):
        store.append(Keyframe(0., np.zeros(3), 0., points))
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("bad_json", ["null", "{}", "{"])
def test_corrupt_metadata_and_frame_gap(tmp_path, bad_json):
    store = KeyframeStore(tmp_path)
    store.append(_frame(1.))
    path = tmp_path / "00000000"
    (path / "pose.json").write_text(bad_json, encoding="utf-8")
    with pytest.raises(ValueError, match="metadata"):
        KeyframeStore(tmp_path)
    path.rename(tmp_path / "00000001")
    with pytest.raises(ValueError, match="incomplete"):
        KeyframeStore(tmp_path)


@pytest.mark.parametrize("damage", ["truncate", "bit_flip", "header"])
def test_cloud_damage_fails_lazily_even_when_point_count_matches(tmp_path, damage):
    store = KeyframeStore(tmp_path)
    store.append(_frame(1.))
    path = tmp_path / "00000000" / "cloud.pcd"
    binary = path.read_bytes()
    assert b"DATA binary\n" in binary
    if damage == "header":
        binary = binary.replace(b"DATA binary", b"DATA")
    elif damage == "truncate":
        binary = binary[:-1]
    else:
        binary = binary[:-1] + bytes([binary[-1] ^ 1])
    path.write_bytes(binary)
    reopened = KeyframeStore(tmp_path)
    assert len(reopened.metadata) == 1
    with pytest.raises(ValueError, match="Damaged"):
        list(reopened)
