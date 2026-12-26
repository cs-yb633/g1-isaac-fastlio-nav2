"""Read-only FSM polling. A blocked SDK call must never block the ROS executor."""

from dataclasses import dataclass
from threading import Event, Lock, Thread
from typing import Optional


@dataclass(frozen=True)
class FsmSample:
    fsm_id: Optional[int] = None
    stamp_ns: int = 0
    started: float = 0.0


class FsmMonitor:
    # Charge the whole RPC to the sample's age, including time spent in the SDK.
    MAX_AGE_SEC = 0.35

    def __init__(self, read, stamp_ns, monotonic, interval):
        self._read = read
        self._stamp_ns = stamp_ns
        self._monotonic = monotonic
        self._period = min(0.20, max(0.05, interval / 2))
        self._lock = Lock()
        self._wake = Event()
        self._closed = False
        self._generation = 0
        self._last_stamp_ns = 0
        self._sample = FsmSample()
        self._thread = Thread(target=self._run, name="g1_fsm_read", daemon=True)
        self._thread.start()

    def sample(self):
        with self._lock:
            sample = self._sample
        if 0 <= self._monotonic() - sample.started <= self.MAX_AGE_SEC:
            return sample
        return FsmSample()

    def invalidate(self):
        with self._lock:
            self._generation += 1
            self._sample = FsmSample()
            self._wake.set()

    def close(self):
        with self._lock:
            self._closed = True
            self._wake.set()
        self._thread.join(timeout=0.1)

    def _run(self):
        # Exactly one in-flight GetFsmId, even if the SDK never returns.
        while True:
            with self._lock:
                if self._closed:
                    return
                generation = self._generation
                self._wake.clear()
            started = self._monotonic()
            sample = FsmSample()
            try:
                stamp = self._stamp_ns()
                fsm = self._read()
                if (type(fsm) is int and stamp > self._last_stamp_ns
                        and 0 <= self._monotonic() - started <= self.MAX_AGE_SEC):
                    sample = FsmSample(fsm, stamp, started)
                    self._last_stamp_ns = stamp
            except Exception:
                # A failed read must replace, never extend, the previous sample.
                pass
            with self._lock:
                if self._closed:
                    return
                if generation == self._generation:
                    self._sample = sample
            self._wake.wait(max(0.0, self._period - (self._monotonic() - started)))
