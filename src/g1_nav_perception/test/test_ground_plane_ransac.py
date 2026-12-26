import numpy as np
import pytest

from g1_nav_perception.ground_plane_ransac import GroundConfig, GroundSegmenter


def _floor(pitch=0, roll=0, offset=0):
    x, y = np.meshgrid(np.arange(0.31, 1.80, 0.025), np.arange(-0.49, 0.5, 0.025))
    z = x * np.tan(np.deg2rad(pitch)) + y * np.tan(np.deg2rad(roll)) + offset
    return np.column_stack((x.ravel(), y.ravel(), z.ravel()))


@pytest.mark.parametrize("pitch", [-10, 5, 10])
def test_ramp_with_roll_and_low_box(pitch):
    points = _floor(pitch, roll=3, offset=0.015)
    box = (abs(points[:, 0] - 1.15) < 0.14) & (abs(points[:, 1]) < 0.12)
    points[box, 2] += 0.08
    points[:, 2] += np.random.default_rng(21).normal(0.0, 0.002, len(points))
    result = GroundSegmenter().segment(points)
    assert not result.fallback
    normal = np.array([-np.tan(np.deg2rad(pitch)), -np.tan(np.deg2rad(3)), 1.0])
    plane = np.r_[normal, -0.015] / np.linalg.norm(normal)
    assert result.plane == pytest.approx(plane, abs=0.0005)
    assert np.array_equal(result.obstacles, points[box])
    assert np.array_equal(result.ground, points[~box])
    assert not len(result.negative)
    assert np.array_equal(result.plane, GroundSegmenter().segment(points).plane)


def test_signed_distance_is_perpendicular_to_plane():
    points = _floor(10)
    # A vertical rise of 6 cm has a smaller perpendicular height on the ramp.
    tests = points[:2].copy()
    tests[:, 2] += [0.06, 0.061]
    result = GroundSegmenter().segment(np.vstack((points, tests)))
    assert np.array_equal(result.obstacles, tests[1:])


def test_float32_thresholds_and_nonfinite_input():
    pts = np.array([[0.4, 0, h] for h in (
        0.059, 0.060, 1.65, 1.651, -0.12, -0.121, np.nan, np.inf
    )], dtype=np.float32)
    result = GroundSegmenter().segment(pts)
    assert result.fallback
    assert np.array_equal(result.ground, pts[[0, 4]])
    assert np.array_equal(result.obstacles, pts[[1, 2]])
    assert np.array_equal(result.ceiling, pts[[3]])
    assert np.array_equal(result.negative, pts[[5]])


def test_negative_step_even_with_larger_lower_landing():
    step = _floor()
    lower = step[:, 0] > 0.60
    step[lower, 2] -= 0.25
    segmenter = GroundSegmenter()
    first = segmenter.segment(step)
    assert not first.fallback
    assert np.array_equal(first.negative, step[lower])
    assert not len(first.virtual_obstacles)
    second = segmenter.segment(step)
    virtual = second.virtual_obstacles
    assert len(virtual) == 12 * 10
    assert virtual[:, 0].min() == pytest.approx(0.65)
    assert np.all(virtual[:, 2] > 0.06)
    assert not len(second.obstacles)
    assert not len(segmenter.segment(_floor()).virtual_obstacles)
    assert not len(segmenter.segment(step).virtual_obstacles)
    segmenter.reset()
    assert not len(segmenter.segment(step).virtual_obstacles)


def test_only_persistent_bounded_hole_is_marked():
    pts = _floor()
    gap = ((pts[:, 0] >= 0.8) & (pts[:, 0] < 1.1) & (abs(pts[:, 1]) < 0.20))
    interrupted = pts[~gap]
    segmenter = GroundSegmenter()
    assert not len(segmenter.segment(interrupted).virtual_obstacles)
    assert not len(segmenter.segment([]).virtual_obstacles)
    assert not len(segmenter.segment(interrupted).virtual_obstacles)
    confirmed = segmenter.segment(interrupted)
    assert not len(confirmed.negative)
    assert len(confirmed.virtual_obstacles) == 3 * 4
    assert np.all(abs(confirmed.virtual_obstacles[:, 0] - 0.95) < 0.15)
    assert np.all(abs(confirmed.virtual_obstacles[:, 1]) < 0.2)


def test_no_alert_at_fov_edge_or_from_one_bad_pixel():
    pts = _floor()
    pts = pts[pts[:, 0] < 0.8]
    pts[0, 2] = -0.25
    outside = [[0.20, 0, -0.25], [1.9, 0, -0.25], [0.9, -0.51, -0.25]] * 4
    segmenter = GroundSegmenter()
    for _ in range(3):
        result = segmenter.segment(np.vstack((pts, outside)))
        assert len(result.negative) == 1
        assert not len(result.virtual_obstacles)


def test_fallback_previous_plane_then_nominal_after_reset():
    segmenter = GroundSegmenter()
    good = segmenter.segment(_floor(8))
    for bad in ([], _floor(8)[:2], _floor(8)[:30], _floor(25), _floor(offset=0.08)):
        result = segmenter.segment(bad)
        assert result.fallback
        assert np.array_equal(result.plane, good.plane)
    segmenter.reset()
    empty = segmenter.segment([])
    assert empty.fallback
    assert np.array_equal(empty.plane, [0, 0, 1, 0])
    assert empty.obstacles.shape == empty.virtual_obstacles.shape == (0, 3)


def test_ground_limits_are_configurable():
    rejected = GroundSegmenter(GroundConfig(max_slope_deg=8)).segment(_floor(10))
    assert rejected.fallback
    single = GroundSegmenter(GroundConfig(confirmation_frames=1)).segment(_floor(offset=-0.25))
    assert single.fallback
    assert len(single.virtual_obstacles) > 0
    with pytest.raises(ValueError):
        GroundConfig(confirmation_frames=0)
