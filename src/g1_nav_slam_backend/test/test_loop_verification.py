"""Exercise loop verification against real point-to-plane ICP outcomes."""

import math

import numpy as np
import pytest

from g1_nav_localization.icp_3d_logic import se2_to_matrix
from g1_nav_slam_backend.backend import PgoConfig, verify_loop
from g1_nav_slam_backend.keyframe_store import Keyframe


def _walls(end_wall=True):
    heights = (-0.2, 0.45, 1.1)
    walls = [(x, y, z) for x in np.linspace(-4, 4, 121) for y in (-2., 2.) for z in heights]
    if end_wall:
        walls.extend((4., y, z) for y in np.linspace(-1.9, 1.9, 60) for z in heights)
    return np.asarray(walls, dtype=np.float32)


def _verify(points, scan, *, prediction=(0., 0., 0.), yaw=0., dz=0., **limits):
    reference = Keyframe(0., np.zeros(3), 1., points)
    current = Keyframe(20., np.asarray(prediction), 1. + dz, scan)
    return verify_loop(reference, current, yaw, current.pose, PgoConfig(**limits))


@pytest.mark.parametrize("baseline", [(0.2, -0.16), (1.25, 0.95)])
def test_icp_measures_current_in_reference_with_height_and_wrapped_yaw(baseline):
    points = _walls()
    dz = 0.24
    truth = np.array([*baseline, math.radians(179)])
    transform = se2_to_matrix(*truth, z=dz)
    scan = (points - transform[:3, 3]) @ transform[:3, :3]
    # The larger baseline needs the odometry seed. The predicted heading wraps at pi.
    prediction = (truth[0] + 0.12, truth[1] - 0.08, math.radians(-176))
    estimate, reason = _verify(points, scan, prediction=prediction, yaw=math.pi, dz=dz)
    assert reason == ""
    np.testing.assert_allclose(estimate, truth, atol=1e-4)


def test_perfect_corridor_fit_is_rejected_when_longitudinal_motion_is_unobservable():
    corridor = _walls(end_wall=False)
    assert _verify(corridor, corridor) == (None, "degenerate")


def test_svd_fallback_without_usable_wall_normals_is_rejected():
    repeated_return = np.ones((50, 3))
    assert _verify(repeated_return, repeated_return) == (None, "degenerate")


def test_low_overlap_is_rejected_even_with_exact_inlier_correspondences():
    points = _walls()
    scan = np.vstack([points, points + [25., 0., 0.]])
    assert _verify(points, scan) == (None, "low_inlier_ratio")
    assert _verify(points, scan, min_inlier_ratio=0.45)[1] == ""


def test_high_rmse_is_rejected_even_with_all_points_inside_correspondence_radius():
    points = _walls()
    scan = points + [0., 0., 0.20]
    assert _verify(points, scan) == (None, "rmse_exceeds_limit")
    assert _verify(points, scan, max_rmse_m=0.21)[1] == ""


@pytest.mark.parametrize("prediction, limits", [
    ((0.2, 0.2, 0.), {"max_loop_translation_m": 0.25}),
    ((0., 0., -0.3), {"max_loop_yaw_rad": 0.25}),
])
def test_perfect_icp_fit_must_also_pass_odometry_gates(prediction, limits):
    points = _walls()
    assert _verify(points, points, prediction=prediction)[1] == ""
    assert _verify(points, points, prediction=prediction, **limits) == (None, "odom_inconsistent")
