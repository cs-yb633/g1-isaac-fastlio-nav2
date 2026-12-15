"""Guarded Unitree LocoClient integration for real-robot velocity commands."""

import time
from typing import Callable, Iterable, Optional, Tuple

from .velocity_safety import STOPPED, Velocity


# The pinned G1 LocoClient defines 500 as Start/Walk; newer firmware also uses 801.
LOCOMOTION_FSM_ID = 500
DEFAULT_ALLOWED_FSM_IDS: Tuple[int, ...] = (500, 801)


class UnitreeLocoBackend:
    """Thin SDK adapter whose imports and initialization are deliberately lazy."""

    def __init__(self) -> None:
        self._client = None

    def connect(self, network_interface: str, timeout_sec: float = 1.0) -> None:
        if not network_interface:
            raise ValueError("network_interface must not be empty")

        # Keeping these imports inside connect is a safety property: creating a
        # dry-run command sink never imports or initializes the Unitree SDK.
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

        ChannelFactoryInitialize(0, network_interface)
        client = LocoClient()
        if hasattr(client, "SetTimeout"):
            client.SetTimeout(timeout_sec)
        client.Init()
        self._client = client

    def _connected_client(self):
        if self._client is None:
            raise RuntimeError("Unitree LocoClient is not initialized")
        return self._client

    def get_fsm_id(self) -> int:
        code, fsm_id = self._connected_client().GetFsmId()
        if code != 0 or fsm_id is None:
            raise RuntimeError(f"GetFsmId failed: code={code} fsm_id={fsm_id}")
        return int(fsm_id)

    def set_velocity(self, velocity: Velocity, duration: float) -> None:
        code = self._connected_client().SetVelocity(
            velocity.vx, velocity.vy, velocity.wz, duration
        )
        if code != 0:
            raise RuntimeError(f"SetVelocity failed: code={code}")

    def stop_move(self, duration: float) -> None:
        client = self._connected_client()
        if hasattr(client, "StopMove"):
            code = client.StopMove()
            if code == 0:
                return
        self.set_velocity(STOPPED, duration)


class LocoCommandSink:
    """Apply the dry-run, motion-enable, and cached FSM gates in one place."""

    def __init__(
        self,
        *,
        dry_run: bool,
        enable_motion: bool,
        network_interface: str,
        command_duration: float,
        allowed_fsm_ids: Iterable[int] = DEFAULT_ALLOWED_FSM_IDS,
        fsm_check_interval: float = 0.5,
        monotonic_fn: Callable[[], float] = time.monotonic,
        backend_factory: Callable[[], UnitreeLocoBackend] = UnitreeLocoBackend,
    ) -> None:
        self.dry_run = bool(dry_run)
        self.enable_motion = bool(enable_motion)
        self.command_duration = float(command_duration)
        self.allowed_fsm_ids = tuple(int(item) for item in allowed_fsm_ids)
        if not self.allowed_fsm_ids:
            raise ValueError("allowed_fsm_ids must not be empty")
        if fsm_check_interval < 0.0:
            raise ValueError("fsm_check_interval must be >= 0")
        self.fsm_check_interval = float(fsm_check_interval)
        self._monotonic = monotonic_fn
        self.current_fsm_id: Optional[int] = None
        self._last_fsm_check_time: float = float("-inf")
        self._backend = None

        if self.dry_run:
            return

        self._backend = backend_factory()
        self._backend.connect(network_interface)
        # Startup in non-dry-run mode is read-only until a velocity command
        # passes both the explicit enable flag and a valid FSM check.
        self.refresh_fsm_id()

    def refresh_fsm_id(self) -> Optional[int]:
        if self._backend is None:
            return None
        self.current_fsm_id = self._backend.get_fsm_id()
        self._last_fsm_check_time = self._monotonic()
        return self.current_fsm_id

    def _should_refresh_fsm(self) -> bool:
        if self.fsm_check_interval <= 0.0:
            return True
        if self.current_fsm_id not in self.allowed_fsm_ids:
            return True
        return (self._monotonic() - self._last_fsm_check_time) >= self.fsm_check_interval

    def apply(self, velocity: Velocity) -> str:
        """Apply a safe velocity if every gate passes; return the gate result."""

        if self.dry_run:
            return "dry_run"
        if not self.enable_motion:
            return "motion_disabled"

        if self._should_refresh_fsm():
            self.refresh_fsm_id()
        if self.current_fsm_id not in self.allowed_fsm_ids:
            return "fsm_rejected"

        self._backend.set_velocity(velocity, self.command_duration)
        return "sent"

    def stop(self) -> str:
        """Send an immediate zero-velocity / StopMove command when motion is armed."""
        if self.dry_run:
            return "dry_run"
        if not self.enable_motion:
            return "motion_disabled"
        if self._backend is None:
            return "motion_disabled"
        if hasattr(self._backend, "stop_move"):
            self._backend.stop_move(self.command_duration)
        else:
            self._backend.set_velocity(STOPPED, self.command_duration)
        return "stopped"
