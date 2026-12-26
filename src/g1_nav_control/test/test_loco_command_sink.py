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


def test_failed_and_late_reads_invalidate_sync_cache():
    import pytest
    now = [0.]
    backend = FakeBackend()
    sink = LocoCommandSink(
        dry_run=False, enable_motion=True, network_interface="fake", command_duration=0.3,
        monotonic_fn=lambda: now[0], backend_factory=lambda: backend,
    )

    def fail():
        raise TimeoutError("no reply")

    def late():
        now[0] += 0.36
        return 500

    backend.get_fsm_id = fail
    with pytest.raises(TimeoutError):
        sink.refresh_fsm_id()
    assert sink.current_fsm_id is None
    backend.get_fsm_id = late
    assert sink.apply(Velocity(0.1, 0., 0.)) == "fsm_rejected"
    assert sink.current_fsm_id is None and not backend.set_velocity_calls


def test_background_reader_discards_old_inflight_results_and_times_out():
    from threading import Event
    from time import monotonic, sleep

    backend = FakeBackend()
    now = [1.]
    entered = [Event() for _ in range(4)]
    release = [Event() for _ in range(4)]

    def blocked_read():
        i = backend.fsm_reads
        backend.fsm_reads += 1
        entered[i].set()
        release[i].wait(2)
        return (500, 801, 500, 500)[i]

    backend.get_fsm_id = blocked_read
    sink = LocoCommandSink(
        dry_run=False, enable_motion=True, network_interface="fake", command_duration=0.3,
        monotonic_fn=lambda: now[0], fsm_clock_ns=lambda: int(now[0] * 1e9),
        backend_factory=lambda: backend,
    )
    cmd = Velocity(0.1, 0., 0.)
    try:
        assert entered[0].wait(1)
        now[0] = 1.1
        sink.invalidate_fsm()
        release[0].set()
        assert entered[1].wait(1)
        assert sink.current_fsm_id is None
        assert sink.apply(cmd) == "fsm_rejected"
        assert sink.stop() == "stopped" and backend.stop_calls == [0.3]
        release[1].set()
        end = monotonic() + 1
        while sink.current_fsm_id is None:
            assert monotonic() < end
            sleep(0.005)
        assert sink.fsm_sample().stamp_ns == 1_100_000_000
        assert sink.current_fsm_id == 801 and sink.apply(cmd) == "sent"
        assert entered[2].wait(1)
        now[0] += 0.36
        assert sink.current_fsm_id is None
        release[2].set()
        assert entered[3].wait(1)
        assert sink.apply(cmd) == "fsm_rejected"  # Late 500 cannot revive the lease.
        assert len(backend.set_velocity_calls) == 1
    finally:
        for event in release:
            event.set()
        sink.close()
