import numpy as np
import pytest

from g1_nav_perception.cloud_fusion_logic import CloudFusion, FusionConfig


MS = 1_000_000
T = 1000 * MS
LIDAR = np.array([[1.01, 0.01, 0.2]])
DEPTH = np.array([[0.30, 0.01, 0.08]])


def test_delayed_depth_pairs_before_release_and_deduplicates_3d_voxels():
    fusion = CloudFusion()
    assert fusion.add("mid360", T, LIDAR, T)
    assert fusion.poll(T + 25 * MS)[1] is None
    points = np.vstack((DEPTH, [1.02, 0.02, 0.21], [1.02, 0.02, 0.32]))
    assert fusion.add("d435", T, points, T + 30 * MS)
    now = T + 40 * MS
    status, (stamp, xyz) = fusion.poll(now)
    assert status == dict(mode="fused", mid360_healthy=True, d435_healthy=True, stamp_ns=now)
    assert stamp == T
    np.testing.assert_allclose(xyz, np.vstack((DEPTH, LIDAR, points[-1])))
    assert fusion.poll(T + 100 * MS)[1] is None


def test_high_rate_depth_history_preserves_nearest_match_and_rejects_excess_skew():
    fusion = CloudFusion()
    for i in range(7):
        stamp = T + i * 25 * MS
        assert fusion.add("d435", stamp, DEPTH + i, stamp)
    assert fusion.add("mid360", T + 20 * MS, LIDAR, T + 150 * MS)
    status, (stamp, xyz) = fusion.poll(T + 150 * MS)
    assert status["mode"] == "fused" and stamp == T + 20 * MS
    np.testing.assert_allclose(xyz, np.vstack((LIDAR, DEPTH + 1)))

    t = T + 260 * MS
    assert fusion.add("mid360", t, LIDAR, t)
    status, (stamp, xyz) = fusion.poll(t + 80 * MS)
    assert status["mid360_healthy"] and status["d435_healthy"]
    assert status["mode"] == "mid360_only" and stamp == t
    np.testing.assert_allclose(xyz, LIDAR)


def test_independent_watchdogs_empty_cloud_recovery_and_double_fault():
    fusion = CloudFusion(FusionConfig(mid360_timeout_sec=0.4, d435_timeout_sec=0.2))
    assert fusion.poll(T)[0]["mode"] == "fault"
    assert fusion.add("d435", T, DEPTH, T)
    assert fusion.add("mid360", T, LIDAR, T)
    assert fusion.poll(T)[0]["mode"] == "fused"
    t = T + 210 * MS
    assert fusion.add("mid360", t, LIDAR, t)
    status, (stamp, xyz) = fusion.poll(t + 80 * MS)
    assert status["mode"] == "mid360_only" and not status["d435_healthy"]
    assert stamp == t
    np.testing.assert_allclose(xyz, LIDAR)

    t = T + 350 * MS
    empty = np.empty((0, 3))
    assert fusion.add("mid360", t, empty, t)
    assert fusion.add("d435", t, empty, t)
    status, (stamp, xyz) = fusion.poll(t)
    assert status["mode"] == "fused" and xyz.shape == (0, 3)

    t = T + 760 * MS
    assert fusion.add("d435", t, DEPTH, t)
    status, (stamp, xyz) = fusion.poll(t + 80 * MS)
    assert status["mode"] == "degraded_d435_only" and not status["mid360_healthy"]
    assert stamp == t
    np.testing.assert_allclose(xyz, DEPTH)
    status, cloud = fusion.poll(t + 201 * MS)
    assert status["mode"] == "fault" and cloud is None
    assert not status["mid360_healthy"] and not status["d435_healthy"]


def test_bad_samples_and_replay_cannot_extend_watchdog_after_acquisition():
    fusion = CloudFusion()
    for stamp in (0, T + 1, T - 500 * MS - 1):
        assert not fusion.add("mid360", stamp, LIDAR, T)
    for points in ([[0, 0, np.nan]], [[0, 0]], []):
        assert not fusion.add("d435", T, points, T)
    assert fusion.poll(T)[0]["mode"] == "fault"
    assert fusion.add("mid360", T, LIDAR, T + 350 * MS)
    assert fusion.poll(T + 350 * MS)[1][0] == T
    for stamp in (T, T - 1):
        assert not fusion.add("mid360", stamp, LIDAR, T + 490 * MS)
    assert fusion.poll(T + 500 * MS)[1] is None
    assert fusion.poll(T + 500 * MS + 1)[0]["mode"] == "fault"


def test_rewinding_clock_clears_sensor_history_and_output_watermark():
    fusion = CloudFusion()
    assert fusion.add("mid360", T, LIDAR, T)
    assert fusion.add("d435", T, DEPTH, T)
    assert fusion.poll(T)[0]["mode"] == "fused"
    t = T - 10 * MS
    assert fusion.add("mid360", t, LIDAR, t)
    status, (stamp, xyz) = fusion.poll(t + 100 * MS)
    assert status["mode"] == "mid360_only" and not status["d435_healthy"]
    assert stamp == t
    np.testing.assert_allclose(xyz, LIDAR)


@pytest.mark.parametrize("sensor", ["mid360", "d435"])
def test_high_rate_single_sensor_does_not_starve_or_repeat(sensor):
    fusion = CloudFusion()
    published = []
    for i in range(10):
        stamp = T + i * 20 * MS
        assert fusion.add(sensor, stamp, DEPTH, stamp)
        _, cloud = fusion.poll(stamp)
        if cloud is not None:
            published.append(cloud[0])
        assert fusion.poll(stamp)[1] is None
    assert published == [T + i * 20 * MS for i in range(6)]


@pytest.mark.parametrize("settings", [
    {"mid360_timeout_sec": 0}, {"d435_timeout_sec": -1}, {"sync_slop_sec": -0.01},
    {"voxel_size": 0}, {"voxel_size": np.nan}, {"d435_timeout_sec": np.inf},
])
def test_invalid_fusion_parameters(settings):
    with pytest.raises(ValueError):
        FusionConfig(**settings)


@pytest.mark.parametrize("offset", [-1, 0])
def test_only_same_depth_frame_ground_support_can_remove_lidar_returns(offset):
    fusion = CloudFusion()
    fusion.add("ground", T + offset, LIDAR, T)
    assert fusion.poll(T)[0]["mode"] == "fault"
    fusion.add("d435", T, DEPTH, T)
    fusion.add("mid360", T, LIDAR, T)
    status, (_, xyz) = fusion.poll(T)
    assert status["mode"] == "fused"
    expected = DEPTH if offset == 0 else np.vstack((DEPTH, LIDAR))
    np.testing.assert_allclose(xyz, expected)


def test_late_ground_support_has_bounded_wait_and_cannot_mask_unpaired_returns():
    fusion = CloudFusion()
    fusion.add("d435", T, DEPTH, T)
    fusion.add("mid360", T, LIDAR, T)
    assert fusion.poll(T, expect_ground=True)[1] is None
    fusion.add("ground", T, LIDAR, T + 20 * MS)
    _, (_, xyz) = fusion.poll(T + 20 * MS, expect_ground=True)
    np.testing.assert_allclose(xyz, DEPTH)

    t = T + 100 * MS
    fusion.add("d435", t, DEPTH, t)
    fusion.add("mid360", t, LIDAR, t)
    _, (_, xyz) = fusion.poll(t + 80 * MS, expect_ground=True)
    np.testing.assert_allclose(xyz, np.vstack((DEPTH, LIDAR)))
    t += 600 * MS
    fusion.add("mid360", t, LIDAR, t)
    fusion.add("ground", t, LIDAR, t)
    status, (_, xyz) = fusion.poll(t + 80 * MS, expect_ground=True)
    assert not status["d435_healthy"]
    np.testing.assert_allclose(xyz, LIDAR)
