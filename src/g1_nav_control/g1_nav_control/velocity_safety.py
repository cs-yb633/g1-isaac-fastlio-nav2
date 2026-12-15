"""Pure safety logic for planar velocity commands, deadband, ramping, and watchdog."""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class Velocity:
    """A planar velocity after validation and limiting."""

    vx: float
    vy: float
    wz: float

    @property
    def is_zero(self) -> bool:
        return self.vx == 0.0 and self.vy == 0.0 and self.wz == 0.0


STOPPED = Velocity(0.0, 0.0, 0.0)


def safe_velocity(
    vx: float,
    vy: float,
    wz: float,
    *,
    max_vx: float,
    max_vy: float,
    max_wz: float,
) -> Optional[Velocity]:
    """Validate and clamp a Twist's planar components.

    ``None`` means that at least one input was NaN or infinite.
    Setting ``max_vy=0.0`` disables lateral motion completely.
    """

    values = (float(vx), float(vy), float(wz))
    if not all(math.isfinite(value) for value in values):
        return None

    limits = (float(max_vx), float(max_vy), float(max_wz))
    if not all(math.isfinite(limit) and limit >= 0.0 for limit in limits):
        raise ValueError("velocity limits must be finite and non-negative")

    clamped_vx = max(-limits[0], min(values[0], limits[0]))
    clamped_vy = 0.0 if limits[1] == 0.0 else max(-limits[1], min(values[1], limits[1]))
    clamped_wz = max(-limits[2], min(values[2], limits[2]))
    return Velocity(vx=clamped_vx, vy=clamped_vy, wz=clamped_wz)


def apply_deadband(
    velocity: Velocity,
    *,
    deadband_vx: float = 0.02,
    deadband_vy: float = 0.02,
    deadband_wz: float = 0.03,
) -> Velocity:
    """Zero out tiny sub-threshold velocity jitter so G1 stands cleanly."""
    for name, value in (
        ("deadband_vx", deadband_vx),
        ("deadband_vy", deadband_vy),
        ("deadband_wz", deadband_wz),
    ):
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"{name} must be finite and non-negative")
    return Velocity(
        vx=0.0 if abs(velocity.vx) < deadband_vx else velocity.vx,
        vy=0.0 if abs(velocity.vy) < deadband_vy else velocity.vy,
        wz=0.0 if abs(velocity.wz) < deadband_wz else velocity.wz,
    )


def _step_axis(current: float, target: float, max_acc: float, max_dec: float, dt: float) -> float:
    delta = target - current
    if delta == 0.0:
        return target
    # Decelerating means moving toward zero or reversing direction.
    decelerating = (current > 0.0 and delta < 0.0) or (current < 0.0 and delta > 0.0)
    limit = (max_dec if decelerating else max_acc) * dt
    if abs(delta) <= limit:
        return target
    return current + math.copysign(limit, delta)


class VelocityRamp:
    """Asymmetric acceleration/deceleration limiter for smooth bipedal gaits."""

    def __init__(
        self,
        *,
        max_acc_x: float = 0.50,
        max_dec_x: float = 1.00,
        max_acc_y: float = 0.30,
        max_dec_y: float = 0.60,
        max_acc_wz: float = 0.80,
        max_dec_wz: float = 1.60,
    ) -> None:
        for name, val in (
            ("max_acc_x", max_acc_x),
            ("max_dec_x", max_dec_x),
            ("max_acc_y", max_acc_y),
            ("max_dec_y", max_dec_y),
            ("max_acc_wz", max_acc_wz),
            ("max_dec_wz", max_dec_wz),
        ):
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        self._max_acc_x = float(max_acc_x)
        self._max_dec_x = float(max_dec_x)
        self._max_acc_y = float(max_acc_y)
        self._max_dec_y = float(max_dec_y)
        self._max_acc_wz = float(max_acc_wz)
        self._max_dec_wz = float(max_dec_wz)
        self.current = STOPPED

    def reset(self) -> Velocity:
        """Immediately reset ramped velocity to zero (used on E-stop/timeout)."""
        self.current = STOPPED
        return self.current

    def step(self, target: Velocity, dt: float) -> Velocity:
        if not math.isfinite(dt) or dt <= 0.0:
            return self.current
        self.current = Velocity(
            vx=_step_axis(self.current.vx, target.vx, self._max_acc_x, self._max_dec_x, dt),
            vy=_step_axis(self.current.vy, target.vy, self._max_acc_y, self._max_dec_y, dt),
            wz=_step_axis(self.current.wz, target.wz, self._max_acc_wz, self._max_dec_wz, dt),
        )
        return self.current


class VelocityWatchdog:
    """Track a desired velocity and stop it after a local-clock timeout."""

    def __init__(self, timeout: float) -> None:
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError("watchdog timeout must be finite and positive")
        self.timeout = float(timeout)
        self.desired = STOPPED
        self._last_command_time: Optional[float] = None
        self._timed_out = False

    def accept(self, velocity: Velocity, now: float) -> None:
        """Store a validated command and its node-local receipt time."""

        self.desired = velocity
        self._last_command_time = float(now)
        self._timed_out = False

    def force_stop(self) -> None:
        """Immediately clear desired velocity without waiting for timeout."""
        self.desired = STOPPED
        self._timed_out = True

    def check(self, now: float) -> bool:
        """Stop an expired command; return True only on the timeout edge."""

        if self._last_command_time is None or self._timed_out:
            return False
        elapsed = float(now) - self._last_command_time
        if elapsed <= self.timeout or math.isclose(
            elapsed, self.timeout, rel_tol=1e-12, abs_tol=1e-12
        ):
            return False

        self.desired = STOPPED
        self._timed_out = True
        return True
