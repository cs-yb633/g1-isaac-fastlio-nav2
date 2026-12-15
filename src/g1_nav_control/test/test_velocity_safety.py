"""Unit tests for cmd_vel validation, limiting, deadband, ramping, and watchdog."""

import math

import pytest

from g1_nav_control.velocity_safety import (
    STOPPED,
    Velocity,
    VelocityRamp,
    VelocityWatchdog,
    apply_deadband,
    safe_velocity,
)


LIMITS = {"max_vx": 0.20, "max_vy": 0.0, "max_wz": 0.40}


def test_normal_velocity_is_unchanged():
    velocity = safe_velocity(0.03, 0.0, 0.05, **LIMITS)

    assert velocity is not None
    assert (velocity.vx, velocity.vy, velocity.wz) == (0.03, 0.0, 0.05)


def test_out_of_range_velocity_is_clamped():
    velocity = safe_velocity(1.0, 0.0, -1.0, **LIMITS)

    assert velocity is not None
    assert (velocity.vx, velocity.vy, velocity.wz) == (0.20, 0.0, -0.40)


def test_lateral_velocity_is_forced_to_zero():
    velocity = safe_velocity(0.0, 1.0, 0.0, **LIMITS)

    assert velocity is not None
    assert velocity.vy == 0.0


def test_lateral_velocity_is_clamped_when_enabled():
    velocity = safe_velocity(0.1, 0.5, 0.0, max_vx=0.3, max_vy=0.15, max_wz=0.4)
    assert velocity == Velocity(0.1, 0.15, 0.0)


@pytest.mark.parametrize(
    "values",
    [
        (math.nan, 0.0, 0.0),
        (0.0, math.inf, 0.0),
        (0.0, 0.0, -math.inf),
    ],
)
def test_non_finite_velocity_is_rejected(values):
    assert safe_velocity(*values, **LIMITS) is None


def test_deadband_suppresses_micro_jitter():
    vel = apply_deadband(
        Velocity(0.015, -0.01, 0.025),
        deadband_vx=0.02,
        deadband_vy=0.02,
        deadband_wz=0.03,
    )
    assert vel == STOPPED
    vel2 = apply_deadband(
        Velocity(0.05, 0.0, -0.10),
        deadband_vx=0.02,
        deadband_vy=0.02,
        deadband_wz=0.03,
    )
    assert vel2 == Velocity(0.05, 0.0, -0.10)


def test_velocity_ramp_accelerates_smoothly_and_decelerates_faster():
    ramp = VelocityRamp(max_acc_x=0.5, max_dec_x=1.0, max_acc_wz=1.0, max_dec_wz=2.0)
    v1 = ramp.step(Velocity(0.30, 0.0, 0.50), dt=0.1)
    assert v1.vx == pytest.approx(0.05)
    assert v1.wz == pytest.approx(0.10)
    v2 = ramp.step(Velocity(0.30, 0.0, 0.50), dt=0.5)
    assert v2.vx == pytest.approx(0.30)
    assert v2.wz == pytest.approx(0.50)
    # Deceleration step uses max_dec_x = 1.0 -> drops 0.10 in 0.1s
    v3 = ramp.step(STOPPED, dt=0.1)
    assert v3.vx == pytest.approx(0.20)
    assert v3.wz == pytest.approx(0.30)
    assert ramp.reset() == STOPPED


def test_watchdog_stops_velocity_after_timeout():
    watchdog = VelocityWatchdog(timeout=0.3)
    velocity = safe_velocity(0.03, 0.0, 0.05, **LIMITS)
    assert velocity is not None
    watchdog.accept(velocity, now=10.0)

    assert watchdog.check(now=10.3) is False
    assert watchdog.desired == velocity
    assert watchdog.check(now=10.301) is True
    assert watchdog.desired == STOPPED
    assert watchdog.check(now=11.0) is False
