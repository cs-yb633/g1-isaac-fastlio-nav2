"""In-process G1 SDK transport for simulation only. No DDS participant or hardware."""

import json
import math
import os
import sys
from collections import Counter
from hashlib import sha256
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[5]
SDK = Path(os.environ["UNITREE_SDK"]).resolve()
PROJECT = Path(os.environ.get("NAV_WS", ROOT)).resolve()
PIN = "65691c8a8bc53b98d3976dba4dbf9d5d20b2e7f5"
HASH = "5fbc07b30994676cd2f7994a2389b24e9b51e2c13dfde7e565bfd77898300ce2"
if PIN not in (PROJECT / "docs/DEPENDENCY_LOCK.md").read_text():
    raise RuntimeError("Unexpected project SDK pin")
if (
    sha256((SDK / "unitree_sdk2py/g1/loco/g1_loco_client.py").read_bytes()).hexdigest()
    != HASH
):
    raise RuntimeError("Unexpected LocoClient implementation")
sys.path[:0] = [str(SDK), str(PROJECT / "src/g1_nav_control")]
if os.environ.get("CYCLONE_PYTHON"):
    sys.path.append(os.environ["CYCLONE_PYTHON"])

from g1_nav_control.loco_command_sink import LocoCommandSink, UnitreeLocoBackend
from g1_nav_control.velocity_safety import VelocityWatchdog, safe_velocity
from unitree_sdk2py.g1.loco import g1_loco_client as loco
from unitree_sdk2py.g1.loco.g1_loco_api import LOCO_SERVICE_NAME
from unitree_sdk2py.g1.loco.g1_loco_api import ROBOT_API_ID_LOCO_GET_FSM_ID as GET_FSM
from unitree_sdk2py.g1.loco.g1_loco_api import (
    ROBOT_API_ID_LOCO_SET_VELOCITY as SET_VELOCITY,
)
from unitree_sdk2py.idl.unitree_api.msg.dds_ import (
    Request_,
    Response_,
    ResponseHeader_,
    ResponseStatus_,
)
from unitree_sdk2py.rpc import client_base
from unitree_sdk2py.utils.future import Future

if not Path(loco.__file__).resolve().is_relative_to(SDK):
    raise RuntimeError("SDK path mismatch")

LIMITS = (0.35, 0.14, 0.55)
TTL = 0.35
ZERO = (0.0, 0.0, 0.0)


class LocalTransport:
    """A local service with no channel objects. Accept two registered API IDs only."""

    def __init__(self):
        self.now = 0.0
        self.fsm = 500
        self.command = ZERO
        self.deadline = 0.0
        self.trace = []
        self.count = Counter()

    def Init(self):
        pass

    def SendRequest(self, request, timeout):
        # Exercise the actual IDL codec in memory, including the official header.
        req = Request_.deserialize(request.serialize())
        ident = req.header.identity
        params = json.loads(req.parameter)
        if ident.api_id == GET_FSM and params == {}:
            data = {"data": self.fsm}
            self.count["GetFsmId"] += 1
        elif ident.api_id == SET_VELOCITY and set(params) == {"velocity", "duration"}:
            cmd = tuple(params["velocity"])
            ttl = params["duration"]
            if len(cmd) != 3 or not all(
                math.isfinite(v) and abs(v) <= max_v for v, max_v in zip(cmd, LIMITS)
            ):
                raise ValueError("Invalid simulated velocity")
            if not (ttl == TTL or (ttl == 1.0 and cmd == ZERO)):
                raise ValueError("Invalid simulated command duration")
            if self.fsm not in (500, 801) and cmd != ZERO:
                raise RuntimeError("Non-walking command reached service")
            self.command, self.deadline = cmd, self.now + ttl
            self.count["SetVelocity"] += 1
            if cmd != ZERO:
                self.count["nonzero_velocity"] += 1
            data = {}
        else:
            raise RuntimeError("Forbidden SDK operation")
        self.trace.append(
            dict(time=self.now, api=ident.api_id, parameters=params, data=data)
        )
        response = Response_(
            ResponseHeader_(ident, ResponseStatus_(0)), json.dumps(data), []
        )
        future = Future()
        future.Ready(Response_.deserialize(response.serialize()))
        return future

    def read(self):
        if self.now >= self.deadline and self.command != ZERO:
            self.count["expired"] += 1
            self.command = ZERO
        return self.command


class LocalBackend(UnitreeLocoBackend):
    def __init__(self, transport):
        super().__init__()
        self.transport = transport

    def connect(self, network_interface, timeout_sec=1.0):
        if network_interface != "in-process-only":
            raise RuntimeError("No network connection supported")

        def stub(service):
            if service != LOCO_SERVICE_NAME:
                raise RuntimeError("Unexpected SDK service")
            return self.transport

        # ClientBase normally constructs a DDS ClientStub in its constructor.
        with patch.object(client_base, "ClientStub", stub):
            self._client, self._reader = loco.LocoClient(), loco.LocoClient()
            for client in (self._client, self._reader):
                client.SetTimeout(timeout_sec)
                client.Init()
                if client._ClientBase__stub is not self.transport:
                    raise RuntimeError("In-process stub was not bound")


class CommandLoop:
    def __init__(self):
        self.bus = LocalTransport()
        self.sink = LocoCommandSink(
            dry_run=False,
            enable_motion=True,
            network_interface="in-process-only",
            command_duration=TTL,
            fsm_check_interval=0.0,
            monotonic_fn=lambda: self.bus.now,
            backend_factory=lambda: LocalBackend(self.bus),
        )
        self.watchdog = VelocityWatchdog(TTL)
        self.last_result = None

    def request(self, t, xyz):
        self.bus.now = float(t)
        v = safe_velocity(*xyz, max_vx=LIMITS[0], max_vy=LIMITS[1], max_wz=LIMITS[2])
        if v is None:
            raise ValueError("Invalid simulated command")
        self.last_result = self.sink.apply(v)
        if self.last_result != "sent":
            self.stop(t)
        else:
            self.watchdog.accept(v, self.bus.now)
        return self.bus.read()

    def stop(self, t):
        self.bus.now = float(t)
        self.watchdog.force_stop()
        if self.sink.stop() != "stopped":
            raise RuntimeError("Simulation StopMove failed")
        self.bus.count["StopMove"] += 1
        return self.bus.read()


def self_test():
    sim = CommandLoop()
    assert sim.request(0.0, (0.5, -0.4, 0.7)) == (0.35, -0.14, 0.55)
    sim.bus.now = 0.349
    assert sim.bus.read() != ZERO
    sim.bus.now = 0.351
    assert sim.bus.read() == ZERO and sim.bus.count["expired"] == 1
    assert sim.watchdog.check(0.351) and sim.watchdog.desired.is_zero
    assert not sim.watchdog.check(0.6)
    assert sim.request(0.7, (0.2, 0.0, 0.0)) != ZERO
    sim.bus.fsm = 1  # Inject a changed observation, never issue an FSM command.
    assert sim.request(0.72, (0.2, 0.0, 0.0)) == ZERO
    assert sim.last_result == "fsm_rejected" and sim.bus.count["nonzero_velocity"] == 2
    assert sim.stop(0.74) == ZERO
    return dict(
        clamp=True,
        command_timeout=True,
        watchdog=True,
        rejected_nonwalking=True,
        stop=True,
        counts=dict(sim.bus.count),
        trace=sim.bus.trace,
    )


if __name__ == "__main__":
    print(json.dumps(self_test(), indent=2))
