"""Numerical oracles, fail-closed regression checks, and real offline replays."""

import json
import math

import numpy as np
import pytest
import yaml

from g1_nav_localization.pcd_io import load_pcd_xyz

from . import metrics, run_benchmark
from .replay import Trace, offline
from .scenarios import DT, NAMES, make_scenario


def test_ate_units_percentile_and_shortest_yaw():
    truth = [[0., 0., math.pi - 0.01]] * 3
    observed = [[0., 0., -math.pi + 0.01], [3., 4., math.pi - 0.01], [0., 0., math.pi - 0.01]]
    values = metrics.trajectory_metrics([0, 1, 2], truth, observed)
    assert values["ate_rmse_m"] == pytest.approx(5 / math.sqrt(3))
    assert values["ate_p95_m"] == pytest.approx(4.5)
    assert values["ate_max_m"] == 5.
    assert values["ate_max_rad"] == pytest.approx(0.02)
    assert values["ate_rmse_rad"] == pytest.approx(0.02 / math.sqrt(3))
    assert values["ate_p95_rad"] == pytest.approx(0.018)
    assert values["rpe_1m_segments"] == 0
    assert "rpe_1m_rmse_m" not in values


def test_relative_error_interpolates_distance_time_and_wrapped_heading():
    truth = [(0, 0, 0), (0, 0, 0), (1.5, 0, 0)]
    observed = [(0, 0, 0), (0, 0, 0), (1.8, 0, 0)]
    v = metrics.trajectory_metrics([0, 1, 4], truth, observed)
    assert v["rpe_1m_segments"] == v["rpe_2s_segments"] == 2
    assert v["rpe_1m_rmse_m"] == pytest.approx(0.2)
    assert v["rpe_2s_rmse_m"] == pytest.approx(math.sqrt((0.1**2 + 0.2**2) / 2))
    # Both poses globally rotated through 90 degrees and translated.
    a = [(0, 0, 3.1), (2, 0, -3.1)]
    b = [(7, y, heading + math.pi / 2) for y, _, heading in a]
    v = metrics.trajectory_metrics([0, 4], a, b)
    assert v["rpe_1m_rmse_m"] < 1e-12
    assert v["rpe_2s_rmse_rad"] < 1e-12
    v = metrics.trajectory_metrics([0, 4], a, [(0, 0, 3.1), (2, 0, 3.1)])
    assert v["rpe_1m_rmse_rad"] == pytest.approx(math.pi - 3.1)


@pytest.mark.parametrize("t", [[0, 0], [2, 1], [0, math.nan], [0, math.inf], [0]])
def test_invalid_pairing_fails(t):
    with pytest.raises(ValueError):
        metrics.trajectory_metrics(t, np.zeros((2, 3)), np.zeros((2, 3)))


def test_detection_and_relocalization_denominators():
    scores = metrics.detection_metrics([1, 0, 1, 0, 1], [1, 1, 0, 0, 0])
    assert scores == dict(tp=1, fp=1, fn=2, precision=0.5, recall=1/3)
    ref = (0., 0., math.pi)
    trials = [[(1, ref, (0., 0., 0.)), (3, ref, (0.02, 0., -math.pi))], []]
    v = metrics.relocalization_metrics(trials)
    assert v["relocalization_success_rate"] == 0.5
    assert v["convergence_frames"] == 3
    assert "convergence_frames" not in metrics.relocalization_metrics([[]])


def test_control_derivatives_use_actual_intervals_and_asymmetric_limits():
    t = [0., 0.05, 0.15, 0.20]
    target = np.ones((4, 3))
    v = metrics.control_metrics(t, target, [[0., 0., 0.], [0.025, 0., 0.],
                                            [0.075, 0., 0.], [0.025, 0., 0.]])
    assert v["accel_violation_rate"] == v["jerk_violation_rate"] == 0
    assert v["vy_rmse"] == v["wz_rmse"] == 1
    v = metrics.control_metrics(t[:3], target[:3], [[0., 0., 0.], [0., 0., 1.], [0., 0., 1.]])
    assert v["accel_violation_rate"] == 0.5
    assert v["jerk_violation_rate"] == 1


def test_missing_or_nonfinite_values_and_invalid_thresholds_fail():
    limits = {"x": {"min": 0, "max": 1}}
    for values in ({}, {"x": None}, {"x": True}, {"x": -0.1}, {"x": 1.01},
                   {"x": math.nan}, {"x": math.inf}):
        assert metrics.check_thresholds(values, limits)
    for bad in ({}, {"x": {}}, {"x": {"max": math.nan}}, {"x": {"mx": 1}}):
        assert metrics.check_thresholds({"x": 1}, bad)
    for x in (0, 1):
        assert not metrics.check_thresholds({"x": x}, limits)


@pytest.mark.parametrize("name", NAMES)
def test_deterministic_sensors_and_standard_pcd(name, tmp_path):
    a = make_scenario(name, 71)
    b = make_scenario(name, 71)
    c = make_scenario(name, 72)
    a.save(tmp_path / "map.pcd")
    np.testing.assert_array_equal(load_pcd_xyz(tmp_path / "map.pcd"), a.map_xyz)
    assert np.ptp(a.map_xyz[:, 2]) > 1.
    for left, right in zip(a.frames, b.frames):
        assert left.truth == right.truth and left.odom == right.odom
        np.testing.assert_array_equal(left.scan, right.scan)
        np.testing.assert_array_equal(left.cloud, right.cloud)
    assert not np.array_equal(a.frames[3].cloud, c.frames[3].cloud)
    assert np.isfinite(a.frames[3].cloud).all()
    np.testing.assert_allclose(np.diff([f.t for f in a.frames]), DT)


def test_rooms_corridor_and_initial_pose_are_physically_distinct():
    rooms, hallway, reloc = [make_scenario(n, 5) for n in NAMES[:3]]
    for x in (1.4, 3.6):
        crossing = min(rooms.frames, key=lambda f: abs(x - f.truth[0]))
        assert np.min(np.linalg.norm(rooms.map_xyz[:, :2] - crossing.truth[:2], axis=1)) > 0.5
    assert len(np.unique(hallway.map_xyz[:, 1])) == 2
    assert np.ptp(hallway.map_xyz[:, 0]) == 20.
    assert hallway.frames[-1].truth[0] == 20.
    diff = np.subtract(reloc.initial_pose, reloc.frames[0].truth)
    assert np.linalg.norm(diff[:2]) == pytest.approx(0.3)
    assert abs(diff[2]) >= math.radians(150)


def test_faults_are_independent_and_detect_even_one_leak(tmp_path):
    s = make_scenario("sensor_fault_burst", 3)
    assert s.frames[0].odom[0] == 4.01e24
    drop = [i for i, f in enumerate(s.frames) if f.scan is None and i]
    assert drop == list(range(9, 15))
    assert len(drop) * DT == pytest.approx(0.6)
    assert all(s.frames[i].cloud is not None for i in drop)
    assert all(f.scan is not None for f in s.frames[1:] if f.cloud is None)
    pcd = tmp_path / "map.pcd"
    s.save(pcd)
    trace = offline(s, pcd)
    v = metrics.fault_metrics(trace)
    assert v["unsafe_releases"] == 0 and v["fault_recovery"] == 1
    assert v["lost_attempts"] and v["scan_timeout_attempts"]
    trace.outputs.append((2.91, (0., 0.01, 0.), "lost"))
    values = metrics.fault_metrics(trace)
    assert values["unsafe_releases"] > 0
    permissive = {"common": {"unsafe_releases": {"max": 100}}, s.name: {"fault_recovery": {"min": 0}}}
    assert run_benchmark.verdict(s.name, values, permissive)
    assert metrics.fault_metrics(Trace())["interlock_block_rate"] == 0


def test_latency_requires_motion_real_stop_and_latched_zero():
    move, zero = (0.1, 0., 0.), (0., 0., 0.)
    trace = Trace(
        commands=[(t, move, "estop" if t == 1.1 else "") for t in (0., 0.1, 0.2, 0.9, 1.1, 1.3)],
        outputs=[(t, move, "") for t in (0., 0.05, 0.1, 0.15, 0.2)],
        estops=[(1., True), (1.2, False)],
    )
    trace.outputs.extend([(0.58, zero, "watchdog"), (0.95, move, ""),
                          (1.023, zero, "estop"), (1.31, move, "")])
    v = metrics.omni_metrics(trace)
    assert v["estop_latency_ms"] == pytest.approx(23.)
    assert v["watchdog_ms"] == pytest.approx(380.)
    assert v["unsafe_releases"] == 0
    trace.outputs[5] = (0.58, zero, "lost")
    with pytest.raises(ValueError, match="Expected watchdog"):
        metrics.omni_metrics(trace)
    trace.outputs[5] = (0.58, zero, "watchdog")
    trace.outputs.insert(-1, (1.25, move, ""))  # released, still no fresh command
    assert metrics.omni_metrics(trace)["unsafe_releases"] > 0
    del trace.outputs[-3]
    with pytest.raises(ValueError, match="Missing stop"):
        metrics.omni_metrics(trace)
    trace.outputs[-3] = (0.95, zero, "")
    with pytest.raises(ValueError, match="No motion"):
        metrics.omni_metrics(trace)


def test_offline_gate_writes_both_reports_and_returns_failure(tmp_path):
    limits = yaml.safe_load(run_benchmark.THRESHOLDS.read_text())
    limits["degenerate_corridor"]["ate_rmse_m"] = {"max": 0}
    config = tmp_path / "strict.yaml"
    config.write_text(yaml.safe_dump(limits))
    assert run_benchmark.run("offline", 42, tmp_path, config) == 1
    report = json.loads((tmp_path / "benchmark_report.json").read_text())
    assert not report["passed"]
    failures = [name for name, rec in report["scenarios"].items() if not rec["passed"]]
    assert failures == ["degenerate_corridor"]
    md = (tmp_path / "benchmark_report.md").read_text()
    assert "degenerate_corridor — FAIL" in md and "ate_rmse_m" in md
    assert len(list(tmp_path.glob("*.csv"))) == len(NAMES)
