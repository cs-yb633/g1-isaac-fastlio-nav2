"""Scan Context retrieval, including ties in the coarse Ring Key stage."""

import math

import numpy as np
import pytest

from g1_nav_slam_backend.scan_context import ScanContextIndex


def _rotate(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return points @ np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])


@pytest.mark.parametrize("degrees", [0, 90, 150, 270])
def test_retrieves_reference_and_query_to_reference_yaw(degrees):
    rng = np.random.default_rng(42)
    points = rng.uniform([-12, -8, -1], [14, 16, 2], size=(600, 3))
    # Reflection preserves all radial statistics but scrambles column order.
    decoy = points * [1, -1, 1]
    index = ScanContextIndex()
    assert np.allclose(index.describe(points).mean(axis=1), index.describe(decoy).mean(axis=1))
    index.add(1, decoy)
    index.add(5, points)
    query = _rotate(points, math.radians(degrees))
    index.add(28, query)  # A perfect but temporally adjacent match.
    best, other = index.query(30, query)
    assert (best.keyframe_id, other.keyframe_id) == (5, 1)
    assert best.score == pytest.approx(1.0)
    assert 0 <= other.score < best.score
    assert np.allclose(_rotate(query, best.yaw_rad), points, atol=1e-10)


def test_float32_rotation_preserves_points_on_ring_boundaries():
    points = np.array([[2, 0, 1], [0, 4, 1], [-6, 0, 1], [0, -8, 1]], dtype=np.float32)
    angle = math.radians(150)
    index = ScanContextIndex(max_range=8, rings=4)
    index.add(0, points)
    match, = index.query(15, _rotate(points, angle).astype(np.float32))
    assert match.score == pytest.approx(1.0)
    assert match.yaw_rad == pytest.approx(-angle)


def test_polar_max_height_and_range_filtering():
    index = ScanContextIndex(rings=2, sectors=4, max_range=4.0, min_z=-1.0, max_z=2.0)
    points = np.array([
        [1, 0, 0.5], [1, 0, -0.2], [0, -1, -0.5], [-4, 0, 2],
        [0, 0, 1], [0, 1, -1.1], [1, 1, 2.1], [4.1, 0, 0],
        [np.inf, 0, 0], [0, np.nan, 0], [0, 1, np.nan],
    ])
    assert np.allclose(index.describe(points), [[1.5, 0, 0, 0.5], [0, 0, 3, 0]])


def test_exclusion_before_shortlist_and_gap_boundary():
    index = ScanContextIndex(shortlist_size=1)
    cloud = np.array([[2.5, 0, 0.8], [0, 4.5, 0.5], [-5, -5, 1.1]])
    index.add(1, cloud * [3, 3, 1])  # More distant Ring Key.
    index.add(5, cloud + [0, 0, 0.1])
    index.add(6, cloud)
    index.add(24, cloud)
    matches = index.query(20, cloud, top_k=1)
    assert len(matches) == 1
    assert matches[0].keyframe_id == 5
    assert index.query(19, cloud, top_k=1)[0].keyframe_id == 1


def test_online_insertion_invalid_returns_and_sparse_overlap():
    index = ScanContextIndex(sectors=45)
    empty = np.empty((0, 3))
    cloud = np.array([[1, 0, 1], [0, 3, 1], [-6, 0, 1], [0, -11, 1]])
    assert index.query_and_add(0, empty) == []
    assert index.query_and_add(15, np.full((5, 3), np.nan)) == []
    assert index.query_and_add(30, cloud) == []
    assert index.query(45, empty) == []
    match, = index.query(45, _rotate(cloud, -7 * math.tau / 45))
    assert match.score == pytest.approx(1.0)
    assert match.yaw_rad == pytest.approx(7 * math.tau / 45)
    assert index.query(45, cloud[:1])[0].score == pytest.approx(0.25)
    with pytest.raises(ValueError, match="duplicate"):
        index.add(30, cloud)


@pytest.mark.parametrize("params", [
    {"min_keyframe_gap": 0}, {"max_range": math.inf}, {"min_z": 2, "max_z": 1},
    {"shortlist_size": 0}, {"rings": 1.5}, {"sectors": 0},
])
def test_invalid_index_parameters(params):
    with pytest.raises(ValueError):
        ScanContextIndex(**params)
