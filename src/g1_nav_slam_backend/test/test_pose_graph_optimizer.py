"""Accuracy, robustness, linearization and map export tests for anchored SE(2)."""

import math

import numpy as np
import pytest

from g1_nav_slam_backend.backend import PgoConfig
from g1_nav_slam_backend.keyframe_store import Keyframe
from g1_nav_slam_backend.pose_graph_optimizer import (
    PoseEdge, SE2Model, _loss, optimize_pose_graph, rebuild_global_pcd, relative_pose,
)


@pytest.mark.parametrize("loop_count", [1, 3])
def test_cauchy_loss_and_derivative_only_change_loop_rows(loop_count):
    # Include nearly perfect and distant revisits alongside odometry.
    for ratio in (1e-12, 1., 400., 625.):
        squared = np.full(120 + loop_count, 9. * ratio)
        loops = np.arange(len(squared)) >= 120
        cost, weights = _loss(squared, loops, "cauchy", 3.)
        expected = 120 * 9. * ratio + loop_count * 9. * math.log1p(ratio)
        assert cost == pytest.approx(expected, rel=1e-13, abs=1e-24)
        np.testing.assert_array_equal(weights[~loops], 1.)
        np.testing.assert_allclose(weights[loops], 1. / (1. + ratio), rtol=1e-14)


def _corridor(drift, side, num_loops):
    """Traverse 34 x 26 m at 1 m intervals with biased translation, yaw and random walk."""
    corners = np.array([[0, 0], [34, 0], [34, 26], [0, 26], [0, 0]])
    steps = []
    for d in np.diff(corners, axis=0):
        length = int(np.linalg.norm(d))
        steps.extend([d / length] * length)
    steps = np.array(steps)
    truth = np.column_stack((
        np.vstack(([0, 0], np.cumsum(steps, axis=0))),
        np.r_[np.arctan2(steps[:, 1], steps[:, 0]), 0.],
    ))
    rng = np.random.default_rng(710)
    t = np.linspace(0., 1., len(truth))[:, None]
    odom = truth + drift * t * [0.8, side * 0.6, 0.002]
    odom += np.sin(math.tau * t) * [0.01, 0.01, 0.0007]
    odom[1:] += np.cumsum(rng.normal(size=truth[1:].shape) * [0.001, 0.001, 0.00004], axis=0)
    config = PgoConfig()
    edges = [
        PoseEdge(i, i + 1, relative_pose(a, b), config.odom_information)
        for i, (a, b) in enumerate(zip(odom, odom[1:]))
    ]
    # Only the start/end corner has repeat observations. No ground truth priors
    # are supplied on the other 115+ poses, even for the multiple-loop case.
    for i in range(num_loops):
        j = len(truth) - 1 - i
        measurement = relative_pose(truth[i], truth[j]) + rng.normal(size=3) * [0.01, 0.01, 0.0005]
        edges.append(PoseEdge(i, j, measurement, config.loop_information, True))
    return truth, odom, edges


def _ate(poses, truth):
    # Absolute XY in the anchored frame, with no post-hoc alignment.
    return np.sqrt(np.mean(np.sum((poses[:, :2] - truth[:, :2]) ** 2, axis=1)))


@pytest.mark.parametrize("kernel", ["huber", "cauchy"])
@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("drift", [1.55, 2., 2.45])
def test_single_revisit_recovers_120m_corridor(kernel, side, drift):
    truth, odom, edges = _corridor(drift, side, num_loops=1)
    assert np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1).sum() == 120
    assert 1.5 < np.linalg.norm(odom[-1, :2] - truth[-1, :2]) < 2.5
    assert _ate(odom, truth) > 0.85
    result = optimize_pose_graph(odom, edges, kernel=kernel)
    assert result.converged and result.iterations > 0
    assert result.accepted_loops == (edges[-1],) and not result.rejected_loops, (
        result.iterations, _ate(result.poses, truth), result.poses[-1],
    )
    np.testing.assert_array_equal(result.poses[0], odom[0])
    assert _ate(result.poses, truth) < 0.05


@pytest.mark.parametrize("side", [-1, 1])
def test_cauchy_revisit_near_the_translation_gate(side):
    # Initial loop residual is over 70 sigma. Cauchy IRLS from odometry
    # alone can converge on its flat tail and discard this valid revisit.
    truth, odom, edges = _corridor(2.95, side, num_loops=1)
    error = relative_pose(odom[0], odom[-1]) - edges[-1].measurement
    assert 2.90 < np.linalg.norm(error[:2]) < 3.0
    result = optimize_pose_graph(odom, edges, kernel="cauchy")
    assert result.converged and 0 < result.iterations <= 40
    assert result.accepted_loops == (edges[-1],) and not result.rejected_loops, (
        result.iterations, _ate(result.poses, truth), result.poses[-1],
    )
    np.testing.assert_array_equal(result.poses[0], odom[0])
    assert _ate(result.poses, truth) < 0.05


@pytest.mark.parametrize("kernel", ["huber", "cauchy"])
def test_three_gross_aliases_and_one_in_gate_outlier_do_not_pull_the_map(kernel):
    truth, odom, edges = _corridor(2.45, -1, num_loops=3)
    clean = optimize_pose_graph(odom, edges, kernel=kernel)
    info = PgoConfig().loop_information
    # Deliberately overconfident false co-location constraints.
    aliases = [PoseEdge(i, j, np.zeros(3), info * 100, True)
               for i, j in [(7, 38), (15, 71), (50, 105)]]
    assert all(np.linalg.norm(truth[e.i, :2] - truth[e.j, :2]) > 5 for e in aliases)
    biased = relative_pose(truth[1], truth[119]) + [1.4, 0., 0.]
    assert np.linalg.norm((relative_pose(odom[1], odom[119]) - biased)[:2]) < 3
    # This one passes the odometry gate. IRLS and the final residual test must handle it.
    aliases.append(PoseEdge(1, 119, biased, info, True))
    result = optimize_pose_graph(odom, edges + aliases, kernel=kernel)
    assert result.converged
    assert result.accepted_loops == tuple(edges[-3:])
    assert result.rejected_loops == tuple(aliases)
    np.testing.assert_allclose(result.poses, clean.poses, atol=1e-8)
    assert _ate(result.poses, truth) < 0.05


def test_analytic_jacobians_and_wrapped_headings():
    a = np.array([[8., 1., math.pi - 0.03]])
    b = np.array([[-2., 9., -math.pi + 0.02]])
    z = relative_pose(a, b)
    assert z[0, 2] == pytest.approx(0.05)
    for endpoint, block in enumerate(SE2Model.jacobians(a, b)):
        for axis, delta in enumerate(np.eye(3) * 1e-6):
            da, db = (delta, 0.) if endpoint == 0 else (0., delta)
            derivative = (SE2Model.residuals(a + da, b + db, z)
                          - SE2Model.residuals(a - da, b - db, z)) / 2e-6
            np.testing.assert_allclose(block[:, :, axis], derivative, atol=1e-8)


def test_nonzero_anchor_full_information_and_invalid_graphs():
    poses = np.array([[8., 1., math.pi / 2], [7., 1., -2.]])
    info = np.array([[2., 0.3, 0.4], [0.3, 4., 0.1], [0.4, 0.1, 1.]])
    measurement = np.array([2., 1., math.pi])
    edge = PoseEdge(0, 1, measurement, info)
    result = optimize_pose_graph(poses, [edge])
    assert result.converged
    np.testing.assert_array_equal(result.poses[0], poses[0])
    np.testing.assert_allclose(result.poses[1], [7., 3., -math.pi / 2], atol=1e-7)
    for edges in ([], [PoseEdge(0, 1, measurement, info, True)], [PoseEdge(0, 1, measurement, -info)],
                  [PoseEdge(0, 3, measurement, info)], [PoseEdge(1, 1, measurement, info)]):
        with pytest.raises(ValueError):
            optimize_pose_graph(poses, edges)


def test_pcd_transforms_and_centroids_across_unequal_batches():
    dense = np.tile([[0.2, 0.1, 0.2]], (131072, 1))
    frames = [
        Keyframe(1., np.zeros(3), 1., dense),
        Keyframe(2., np.zeros(3), 1., np.array([[-0.7, 0.3, 0.6], [-1.5, 1.3, 1.5]])),
    ]
    poses = np.array([[-1., 0., math.pi / 2], [-1., 0., 0.]])
    cloud = rebuild_global_pcd(frames, poses, 1.)
    assert cloud.shape == (2, 3)
    expected = (len(dense) * np.array([-1.1, 0.2, 1.2]) + [-1.7, 0.3, 1.6]) / (len(dense) + 1)
    np.testing.assert_allclose(cloud, [[-2.5, 1.3, 2.5], expected], atol=1e-7)
    assert len(rebuild_global_pcd(frames, poses, 0.)) == len(dense) + 2


def _corridor_scan(pose):
    """Cast 360 rays at two nested rectangles to simulate a 3 m wide hallway."""
    angles = np.deg2rad(np.arange(360)) + 0.001
    rays = np.array([np.cos(angles), np.sin(angles)])
    distance = np.full(len(angles), np.inf)
    for lo, hi in (([-1.5, -1.5], [35.5, 27.5]), ([1.5, 1.5], [32.5, 24.5])):
        for axis in (0, 1):
            other = 1 - axis
            for wall in (lo[axis], hi[axis]):
                t = (wall - pose[axis]) / rays[axis]
                hit = pose[other] + t * rays[other]
                valid = (t > 0) & (hit >= lo[other]) & (hit <= hi[other])
                distance[valid] = np.minimum(distance[valid], t[valid])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    xy = (rays * distance).T @ np.array([[c, -s], [s, c]])
    return np.vstack([np.column_stack((xy, np.full(len(xy), z))) for z in (-0.8, 0., 0.5)])


def test_120m_offline_replay_detects_its_own_revisit(tmp_path, capsys):
    import json

    from g1_nav_slam_backend import g1_offline_pgo
    from g1_nav_slam_backend.keyframe_store import KeyframeStore

    truth, odom, _ = _corridor(2., -1, num_loops=0)
    store = KeyframeStore(tmp_path / "keyframes")
    for i, (raw, actual) in enumerate(zip(odom, truth)):
        store.append(Keyframe(i / 2., raw, 1., _corridor_scan(actual)))
    assert g1_offline_pgo.main([
        "--keyframes", str(store.directory), "--output-dir", str(tmp_path),
    ]) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["converged"] and report["accepted_loops"] == 1
    assert report["rejected_loops"] > 0
    assert report["before"]["translation_rmse_m"] > 1.9
    assert report["after"]["translation_rmse_m"] < 0.05
    exported = np.loadtxt(tmp_path / "trajectory_pgo.csv", delimiter=",", skiprows=1)
    assert _ate(exported, truth) < 0.05
