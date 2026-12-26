"""Deterministic boundaries, priorities and recovery conditions. No ROS clock."""

from dataclasses import replace
import json
import math

import pytest

from g1_nav_supervisor.supervisor_fsm import (
    LocalizationStatus, MotionStatus, Snapshot, State, SupervisorFSM,
    parse_localization, parse_motion,
)


GOOD = Snapshot(
    localization=LocalizationStatus("TRACKING", True, 123, ""),
    motion=MotionStatus(False, 500, "sent", True, 123), fsm_age_ns=0,
    localization_age_ns=0, motion_age_ns=0, scan_age_ns=0, odom_age_ns=0,
)
DRIVING = replace(GOOD, goal_active=True)
LOST = replace(GOOD, localization=LocalizationStatus("LOST", False, 124, "odom_jump"))
DEGRADED = replace(GOOD, localization=LocalizationStatus("DEGRADED", True, 124, "fitness"))
STOP = replace(GOOD, e_stop=True)


def test_initialization_goal_and_idle():
    fsm = SupervisorFSM()
    for sample in (Snapshot(), replace(GOOD, motion=MotionStatus(False, None, "dry_run")),
                   replace(GOOD, localization=LocalizationStatus("LOCALIZING", False, 1, ""))):
        out = fsm.update(0, sample)
        assert out.state == State.BOOTING
        assert out.fault_reasons and not out.allow_new_goals and not out.cancel_nav_goal
    assert fsm.update(1, GOOD).allow_new_goals
    nav = fsm.update(2, replace(DRIVING, motion=MotionStatus(False, 801, "idle", True, 124)))
    assert nav.state == State.NAVIGATING
    assert not nav.cancel_nav_goal and not nav.fault_reasons
    assert fsm.update(3, GOOD).state == State.READY


def test_unobserved_robot_with_active_goal_is_not_a_safe_cold_start():
    out = SupervisorFSM().update(0, Snapshot(goal_active=True))
    assert out.cancel_nav_goal and out.state == State.FAULT_CANCELLED


@pytest.mark.parametrize("sample,reason", [
    (LOST, "localization_lost"),
    (replace(GOOD, localization=replace(GOOD.localization, tf_valid=False)),
     "localization_invalid"),
    (replace(GOOD, localization=None), "localization_invalid"),
    (replace(GOOD, localization=LocalizationStatus("UNINITIALIZED", False, 1, "")),
     "localization_uninitialized"),
    (replace(GOOD, motion=None), "motion_invalid"),
    (replace(GOOD, motion=MotionStatus(False, None, "idle")), "fsm_unknown"),
    (replace(GOOD, motion=MotionStatus(False, 501, "idle")), "fsm_not_walking"),
    (replace(GOOD, motion=MotionStatus(False, 500, "fsm_rejected")), "motion_fsm_rejected"),
    (replace(GOOD, motion=MotionStatus(False, 500, "error")), "motion_error"),
    (replace(GOOD, scan_age_ns=None), "scan_missing"),
    (replace(GOOD, odom_age_ns=-1), "odom_stale"),
])
def test_immediate_fault_and_latched_recovery(sample, reason):
    fsm = SupervisorFSM()
    fsm.update(0, DRIVING)
    fault = fsm.update(1, replace(sample, goal_active=True))
    assert fault.state == State.FAULT_CANCELLED and fault.cancel_nav_goal
    assert reason in fault.fault_reasons and fault.operator_reset_required
    assert not fault.allow_new_goals and not fault.engage_soft_estop
    assert fsm.update(2, sample, reset=True).operator_reset_required
    assert reason in fsm.update(3, GOOD).fault_reasons
    for blocked in (DRIVING, replace(GOOD, cancel_pending=True), DEGRADED,
                    replace(GOOD, scan_age_ns=330_000_000)):
        assert fsm.update(4, blocked, reset=True).state == State.FAULT_CANCELLED
    ready = fsm.update(5, GOOD, reset=True)
    assert ready.allow_new_goals and not ready.cancel_nav_goal and not ready.fault_reasons


@pytest.mark.parametrize("stop", [
    STOP, replace(GOOD, motion=MotionStatus(True, 500, "stopped", True, 123)),
    replace(GOOD, cancel_overdue=True),
])
def test_stop_has_priority_and_requires_both_clear_and_reset(stop):
    fsm = SupervisorFSM()
    fsm.update(0, LOST)
    out = fsm.update(1, stop, reset=True)
    assert out.state == State.ESTOP_LATCHED
    assert out.cancel_nav_goal and out.engage_soft_estop
    assert fsm.update(2, LOST, reset=True).state == State.ESTOP_LATCHED
    assert fsm.update(3, GOOD).operator_reset_required
    old = fsm.update(4, GOOD, reset=True)
    assert old.state == State.ESTOP_LATCHED and "fsm_before_clear" in old.fault_reasons
    recovered = replace(GOOD, motion=replace(GOOD.motion, fsm_stamp_ns=124))
    assert fsm.update(4, recovered, reset=True).state == State.READY
    assert fsm.update(5, stop).state == State.ESTOP_LATCHED


@pytest.mark.parametrize("name,limit", [
    ("scan", 300_000_000), ("odom", 300_000_000),
    ("localization", 300_000_000), ("motion", 1_150_000_000),
])
def test_heartbeat_grace_never_renews_itself(name, limit):
    fsm = SupervisorFSM()

    def aged(age):
        return replace(DRIVING, **{name + "_age_ns": age})

    assert fsm.update(0, aged(limit)).state == State.NAVIGATING
    assert fsm.update(1, aged(limit + 1)).state == State.DEGRADED_HOLD
    assert fsm.update(2, DRIVING).state == State.NAVIGATING
    hold = fsm.update(3, aged(limit + 50_000_000))
    assert hold.state == State.DEGRADED_HOLD and not hold.cancel_nav_goal
    expired = fsm.update(4, aged(limit + 50_000_001))
    assert expired.cancel_nav_goal and name + "_stale" in expired.fault_reasons


def test_degraded_deadline_is_continuous_and_resets_after_tracking():
    fsm = SupervisorFSM(max_degraded_sec=0.5)
    degraded = replace(DEGRADED, goal_active=True)
    assert fsm.update(0, degraded).state == State.DEGRADED_HOLD
    assert fsm.update(499_999_999, DRIVING).state == State.NAVIGATING
    assert not fsm.update(500_000_000, degraded).allow_new_goals
    assert not fsm.update(999_999_999, degraded).cancel_nav_goal
    assert "degraded_timeout" in fsm.update(1_000_000_000, degraded).fault_reasons
    assert fsm.update(1_000_000_001, DEGRADED, reset=True).operator_reset_required


@pytest.mark.parametrize("kwargs", [
    {"heartbeat_timeout_sec": 0}, {"heartbeat_grace_sec": -1},
    {"motion_timeout_sec": math.nan}, {"max_degraded_sec": math.inf},
])
def test_bad_durations(kwargs):
    with pytest.raises(ValueError):
        SupervisorFSM(**kwargs)


def test_monotonic_time_only():
    fsm = SupervisorFSM()
    fsm.update(5, GOOD)
    with pytest.raises(ValueError):
        fsm.update(4, GOOD)


def test_json_contracts():
    loc = dict(state="DEGRADED", tf_valid=True, stamp_ns=124, reject_reason="fitness")
    assert parse_localization(json.dumps(loc)) == DEGRADED.localization
    assert not parse_localization(json.dumps(dict(loc, localized=False))).tf_valid
    for key, value in (("stamp_ns", True), ("stamp_ns", 0), ("tf_valid", 1), ("state", "ok")):
        with pytest.raises(ValueError):
            parse_localization(json.dumps({**loc, key: value}))
    motion = dict(e_stop=False, fsm_id=500, last_result="sent", fsm_valid=True, fsm_stamp_ns=123)
    assert parse_motion(json.dumps(motion)) == GOOD.motion
    for key, value in (("e_stop", "false"), ("fsm_id", "500"), ("last_result", 0)):
        with pytest.raises(ValueError):
            parse_motion(json.dumps({**motion, key: value}))
    for parser in (parse_motion, parse_localization):
        for invalid in ("null", "[]", "{", "{}"):
            with pytest.raises(ValueError):
                parser(invalid)


def test_dual_clock_heartbeat_replay_and_future_stamps():
    from g1_nav_supervisor.heartbeats import Heartbeat

    beat = Heartbeat()
    assert beat.age(1, 1) is None
    assert not beat.observe(1, 10, 0)
    assert beat.observe(1, 10, 8)
    assert not beat.observe(2, 11, 8)
    assert not beat.observe(3, 11, 7)
    assert not beat.observe(4, 11, 12)
    assert beat.age(4, 20) == 12
    assert beat.age(51, 11) == 50  # paused ROS clock
    assert beat.age(51, 7) < 0
    assert beat.observe(51, 11, 11)
    assert beat.age(51, 11) == 0
    motion = Heartbeat()
    assert motion.observe(7, 100)
    assert motion.age(100, 900) == 93


@pytest.mark.parametrize("bad", [
    replace(GOOD, fsm_age_ns=None), replace(GOOD, fsm_age_ns=-1),
    replace(GOOD, fsm_age_ns=500_000_001), replace(GOOD, fsm_after_ns=123),
    replace(GOOD, motion=replace(GOOD.motion, fsm_valid=False)),
    replace(GOOD, motion=MotionStatus(False, 500, "idle")),
])
def test_reset_requires_valid_post_clear_hardware_measurement(bad):
    fsm = SupervisorFSM()
    fsm.update(0, replace(STOP, motion=replace(STOP.motion, fsm_stamp_ns=100)))
    assert not fsm.update(1, bad, reset=True).allow_new_goals
    sample = replace(GOOD, motion=MotionStatus(False, 801, "idle", True, 126),
                     fsm_age_ns=500_000_000, fsm_after_ns=125)
    assert fsm.update(2, sample, reset=True).allow_new_goals


@pytest.mark.parametrize("changes", [
    dict(fsm_valid=False), dict(fsm_valid=1), dict(fsm_stamp_ns=True),
    dict(fsm_stamp_ns=0), dict(fsm_stamp_ns=-1), dict(dry_run=True), dict(allowed_fsm_ids=[801]),
])
def test_malformed_hardware_metadata_never_confirms_walking(changes):
    payload = dict(e_stop=False, fsm_id=500, last_result="sent", fsm_valid=True, fsm_stamp_ns=1)
    payload.update(changes)
    motion = parse_motion(json.dumps(payload))
    assert not motion.fsm_valid
    assert not SupervisorFSM().update(0, replace(GOOD, motion=motion)).allow_new_goals
