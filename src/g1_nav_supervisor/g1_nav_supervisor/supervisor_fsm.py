"""Pure safety policy. All elapsed times are supplied by the caller in ns."""

from dataclasses import dataclass
from enum import Enum
import json
import math
from typing import Optional


WALKING_FSM_IDS = (500, 801)
FSM_MAX_AGE_NS = 500_000_000


class State(str, Enum):
    BOOTING = "BOOTING"
    READY = "READY"
    NAVIGATING = "NAVIGATING"
    DEGRADED_HOLD = "DEGRADED_HOLD"
    FAULT_CANCELLED = "FAULT_CANCELLED"
    ESTOP_LATCHED = "ESTOP_LATCHED"


@dataclass(frozen=True)
class LocalizationStatus:
    state: str
    tf_valid: bool
    stamp_ns: int
    reject_reason: str


@dataclass(frozen=True)
class MotionStatus:
    e_stop: bool
    fsm_id: Optional[int]
    last_result: str
    fsm_valid: bool = False
    fsm_stamp_ns: int = 0


def _payload(raw):
    data = json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError("expected JSON object")
    return data


def parse_localization(raw: str) -> LocalizationStatus:
    data = _payload(raw)
    state, stamp = data.get("state"), data.get("stamp_ns")
    valid, reason = data.get("tf_valid"), data.get("reject_reason", "")
    if (state not in ("UNINITIALIZED", "LOCALIZING", "TRACKING", "DEGRADED", "LOST")
            or type(stamp) is not int or stamp <= 0 or type(valid) is not bool
            or not isinstance(reason, str)):
        raise ValueError("invalid localization status")
    if state in ("TRACKING", "DEGRADED") and data.get("localized", True) is not True:
        valid = False
    return LocalizationStatus(state, valid, stamp, reason)


def parse_motion(raw: str) -> MotionStatus:
    data = _payload(raw)
    stopped, fsm, result = data.get("e_stop"), data.get("fsm_id"), data.get("last_result")
    if (type(stopped) is not bool or "fsm_id" not in data
            or (fsm is not None and type(fsm) is not int)
            or not isinstance(result, str) or not result):
        if stopped is True:  # Never discard an asserted stop with a malformed FSM field.
            return MotionStatus(True, None, "error")
        raise ValueError("invalid motion status")
    stamp = data.get("fsm_stamp_ns")
    allowed = data.get("allowed_fsm_ids", list(WALKING_FSM_IDS))
    valid = (data.get("fsm_valid") is True and fsm is not None
             and type(stamp) is int and stamp > 0 and data.get("dry_run", False) is False
             and isinstance(allowed, list) and fsm in allowed)
    return MotionStatus(stopped, fsm, result, valid, stamp if valid else 0)


@dataclass(frozen=True)
class Snapshot:
    localization: Optional[LocalizationStatus] = None
    motion: Optional[MotionStatus] = None
    localization_age_ns: Optional[int] = None
    motion_age_ns: Optional[int] = None
    scan_age_ns: Optional[int] = None
    odom_age_ns: Optional[int] = None
    goal_active: bool = False
    e_stop: bool = False
    cancel_pending: bool = False
    cancel_overdue: bool = False
    fsm_age_ns: Optional[int] = None
    fsm_after_ns: int = 0


@dataclass(frozen=True)
class Decision:
    state: State
    cancel_nav_goal: bool
    engage_soft_estop: bool
    allow_new_goals: bool
    operator_reset_required: bool
    fault_reasons: tuple[str, ...]


class SupervisorFSM:
    """Faults are level-triggered. The ROS adapter coalesces cancel requests."""

    def __init__(self, *, heartbeat_timeout_sec=0.30, motion_timeout_sec=1.15,
                 heartbeat_grace_sec=0.05, max_degraded_sec=1.0):
        durations = (heartbeat_timeout_sec, motion_timeout_sec,
                     heartbeat_grace_sec, max_degraded_sec)
        if (any(not math.isfinite(v) or v < 0 for v in durations)
                or not heartbeat_timeout_sec or not motion_timeout_sec):
            raise ValueError("invalid supervisor timeouts")
        self._timeout, self._motion_timeout, self._grace, self._max_degraded = (
            round(v * 1e9) for v in durations
        )
        self.state = State.BOOTING
        self._degraded_since = None
        self._cause = ()
        self._last_ns = 0
        self._stopped_sample_ns = 0

    def update(self, now_ns: int, sample: Snapshot, *, reset=False) -> Decision:
        """A reset succeeds only if this very snapshot permits an idle READY state."""
        if now_ns < self._last_ns:
            raise ValueError("monotonic clock moved backwards")
        self._last_ns = now_ns
        loc, motion = sample.localization, sample.motion
        waiting, hold, faults = [], [], []
        stopped = sample.e_stop or bool(motion and motion.e_stop)
        if (stopped or sample.cancel_overdue) and motion and motion.fsm_valid:
            self._stopped_sample_ns = max(self._stopped_sample_ns, motion.fsm_stamp_ns)
        if stopped:
            faults.append("e_stop")
        if sample.cancel_overdue:
            faults.append("cancel_overdue")

        for name, age in (("localization", sample.localization_age_ns),
                          ("motion", sample.motion_age_ns),
                          ("scan", sample.scan_age_ns), ("odom", sample.odom_age_ns)):
            limit = self._motion_timeout if name == "motion" else self._timeout
            if age is None:
                waiting.append(name + "_missing")
            elif age < 0 or age > limit + self._grace:
                faults.append(name + "_stale")
            elif age > limit:
                hold.append(name + "_grace")

        if loc is None:
            if sample.localization_age_ns is not None:
                faults.append("localization_invalid")
        elif loc.state == "LOST":
            faults.append("localization_lost")
        elif loc.state in ("UNINITIALIZED", "LOCALIZING"):
            waiting.append("localization_" + loc.state.lower())
        elif not loc.tf_valid or loc.state not in ("TRACKING", "DEGRADED"):
            faults.append("localization_invalid")

        if loc and loc.state == "DEGRADED":
            if self._degraded_since is None:
                self._degraded_since = now_ns
            if now_ns - self._degraded_since >= self._max_degraded:
                faults.append("degraded_timeout")
            else:
                hold.append("localization_degraded")
        else:
            self._degraded_since = None

        if motion is None:
            if sample.motion_age_ns is not None:
                faults.append("motion_invalid")
        else:
            if motion.fsm_id is None:  # The dry-run executor has no SDK reading.
                waiting.append("fsm_unknown")
            elif motion.fsm_id not in WALKING_FSM_IDS:
                faults.append("fsm_not_walking")
            elif not motion.fsm_valid:
                faults.append("fsm_invalid")
            elif not stopped and motion.fsm_stamp_ns <= max(
                    sample.fsm_after_ns, self._stopped_sample_ns):
                faults.append("fsm_before_clear")
            elif sample.fsm_age_ns is None or not 0 <= sample.fsm_age_ns <= FSM_MAX_AGE_NS:
                faults.append("fsm_stale")
            if motion.last_result in ("error", "fsm_rejected"):
                faults.append("motion_" + motion.last_result)

        # Only a goal-free cold start may wait for initial observations.
        if self.state != State.BOOTING or sample.goal_active:
            faults.extend(waiting)
            waiting.clear()

        if stopped or sample.cancel_overdue:
            self.state = State.ESTOP_LATCHED
        elif faults and self.state != State.ESTOP_LATCHED:
            self.state = State.FAULT_CANCELLED
        if faults and not self._cause:
            self._cause = tuple(faults)

        latched = self.state in (State.ESTOP_LATCHED, State.FAULT_CANCELLED)
        if latched:
            if sample.goal_active:
                faults.append("goal_active")
            if sample.cancel_pending:
                faults.append("cancel_pending")
            if reset and not (faults or hold or waiting):
                self.state = State.READY
                self._cause = ()
                latched = False
        elif waiting:
            self.state = State.BOOTING
        elif hold:
            self.state = State.DEGRADED_HOLD
        else:
            self.state = State.NAVIGATING if sample.goal_active else State.READY

        return Decision(
            state=self.state,
            cancel_nav_goal=latched,
            engage_soft_estop=stopped or sample.cancel_overdue,
            allow_new_goals=self.state == State.READY,
            operator_reset_required=latched,
            fault_reasons=tuple(dict.fromkeys((*faults, *waiting, *hold, *self._cause))),
        )
