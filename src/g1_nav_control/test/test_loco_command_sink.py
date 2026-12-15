"""Tests for the SDK initialization, FSM caching, motion gates, and stop."""

from g1_nav_control.loco_command_sink import LocoCommandSink
from g1_nav_control.velocity_safety import Velocity


class FakeBackend:
    def __init__(self, fsm_id=500):
        self.fsm_id = fsm_id
        self.connected_interfaces = []
        self.set_velocity_calls = []
        self.stop_calls = []
        self.fsm_reads = 0

    def connect(self, network_interface):
        self.connected_interfaces.append(network_interface)

    def get_fsm_id(self):
        self.fsm_reads += 1
        return self.fsm_id

    def set_velocity(self, velocity, duration):
        self.set_velocity_calls.append((velocity, duration))

    def stop_move(self, duration):
        self.stop_calls.append(duration)


def test_dry_run_never_constructs_or_initializes_sdk_backend():
    def forbidden_backend_factory():
        raise AssertionError("SDK backend must not be constructed in dry-run")

    sink = LocoCommandSink(
        dry_run=True,
        enable_motion=True,
        network_interface="enp6s0",
        command_duration=0.3,
        backend_factory=forbidden_backend_factory,
    )

    assert sink.apply(Velocity(0.1, 0.0, 0.2)) == "dry_run"
    assert sink.stop() == "dry_run"
    assert sink.current_fsm_id is None


def test_motion_disabled_reads_fsm_but_never_sets_velocity():
    backend = FakeBackend(fsm_id=500)
    sink = LocoCommandSink(
        dry_run=False,
        enable_motion=False,
        network_interface="enp6s0",
        command_duration=0.3,
        backend_factory=lambda: backend,
    )

    result = sink.apply(Velocity(0.1, 0.0, 0.2))

    assert backend.connected_interfaces == ["enp6s0"]
    assert sink.current_fsm_id == 500
    assert result == "motion_disabled"
    assert sink.stop() == "motion_disabled"
    assert backend.set_velocity_calls == []
    assert backend.stop_calls == []


def test_live_motion_caches_fsm_within_interval_and_accepts_801():
    now = [100.0]
    backend = FakeBackend(fsm_id=801)
    sink = LocoCommandSink(
        dry_run=False,
        enable_motion=True,
        network_interface="enp6s0",
        command_duration=0.35,
        fsm_check_interval=0.5,
        monotonic_fn=lambda: now[0],
        backend_factory=lambda: backend,
    )
    assert backend.fsm_reads == 1

    # Within 0.5s window: uses cached FSM without blocking RPC
    now[0] = 100.1
    assert sink.apply(Velocity(0.2, 0.0, 0.1)) == "sent"
    now[0] = 100.2
    assert sink.apply(Velocity(0.2, 0.0, 0.1)) == "sent"
    assert backend.fsm_reads == 1
    assert len(backend.set_velocity_calls) == 2

    # After 0.5s: refreshes FSM; if robot dropped to damp (1), rejects velocity
    backend.fsm_id = 1
    now[0] = 100.6
    assert sink.apply(Velocity(0.2, 0.0, 0.0)) == "fsm_rejected"
    assert backend.fsm_reads == 2
    assert len(backend.set_velocity_calls) == 2

    # Explicit stop invokes backend.stop_move
    assert sink.stop() == "stopped"
    assert backend.stop_calls == [0.35]
