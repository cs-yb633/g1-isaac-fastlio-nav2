"""Unit tests for Mid-360 inverted vs upright floor-plane detection."""

import pytest

from g1_nav_adapter.lidar_check_logic import analyze_lidar_points


def test_detects_inverted_mid360_from_positive_floor_z():
    # Standing G1 raw inverted Mid-360 sees floor near z = +1.20 m
    points = [(1.0 + 0.05 * i, 0.2, 1.20) for i in range(40)]
    points += [(2.0, 1.0, 0.0) for _ in range(10)]
    report = analyze_lidar_points(points)
    assert report["status"] == "ok"
    assert report["detected_orientation"] == "inverted"
    assert report["recommended_profile"] == "g1_29dof_rev_1_0_inverted"
    assert report["estimated_sensor_height_m"] == pytest.approx(1.20, abs=0.05)


def test_detects_upright_mid360_from_negative_floor_z():
    # Firmware-rectified upright Mid-360 sees floor near z = -1.18 m
    points = [(1.0 + 0.05 * i, -0.3, -1.18) for i in range(40)]
    points += [(2.5, 0.5, 0.1) for _ in range(10)]
    report = analyze_lidar_points(points)
    assert report["status"] == "ok"
    assert report["detected_orientation"] == "upright"
    assert report["recommended_profile"] == "g1_29dof_rev_1_0_upright"
    assert report["estimated_sensor_height_m"] == pytest.approx(1.18, abs=0.05)


def test_insufficient_points_reports_no_recommendation():
    report = analyze_lidar_points([(1.0, 0.0, 1.2)] * 5)
    assert report["status"] == "insufficient_points"
    assert report["recommended_profile"] is None
