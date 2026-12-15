"""Unit tests for G1 self-body and speckle LaserScan filtering."""

import math

import pytest

from g1_nav_adapter.scan_filter_logic import ScanFilterConfig, filter_scan_ranges


def test_self_body_box_and_min_range_hits_are_removed():
    cfg = ScanFilterConfig(
        min_range=0.38,
        max_range=10.0,
        self_box_x_min=-0.30,
        self_box_x_max=0.30,
        self_box_y_min=-0.36,
        self_box_y_max=0.36,
        enable_speckle_filter=False,
    )
    # Four beams at 0, pi/2, pi, 3pi/2:
    # idx 0 (0 rad): r=0.25 -> inside min_range & box -> inf
    # idx 1 (pi/2): r=0.35 -> inside box y=0.35 -> inf
    # idx 2 (pi): r=2.5 -> valid wall -> 2.5
    # idx 3 (3pi/2): r=15.0 -> beyond max_range -> inf
    out = filter_scan_ranges([0.25, 0.35, 2.5, 15.0], 0.0, math.pi / 2.0, cfg)
    assert math.isinf(out[0])
    assert math.isinf(out[1])
    assert out[2] == pytest.approx(2.5)
    assert math.isinf(out[3])


def test_speckle_filter_removes_isolated_spike_but_keeps_wall():
    cfg = ScanFilterConfig(enable_speckle_filter=True, speckle_max_jump_m=0.5)
    # Wall at 3.0m (indices 1,2,3), isolated dust spike at index 6 (1.0m)
    ranges = [math.inf, 3.0, 3.05, 3.1, math.inf, math.inf, 1.0, math.inf, math.inf]
    out = filter_scan_ranges(ranges, -1.0, 0.1, cfg)
    assert out[1] == pytest.approx(3.0)
    assert out[2] == pytest.approx(3.05)
    assert out[3] == pytest.approx(3.1)
    assert math.isinf(out[6])


def test_non_finite_values_become_inf_or_max_plus_one():
    cfg = ScanFilterConfig(enable_speckle_filter=False, use_inf=False, max_range=12.0)
    out = filter_scan_ranges([math.nan, -1.0, 2.0], 0.0, 0.1, cfg)
    assert out[0] == pytest.approx(13.0)
    assert out[1] == pytest.approx(13.0)
    assert out[2] == pytest.approx(2.0)
