"""Synchronous 200 Hz G1 simulation. Every request advances only simulated time."""

import importlib.util
import json
import math
import os
import stat
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
import onnxruntime as ort
import torch
from avoidance import cart
from pedestrians import people
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.environ["WALKING_DIR"])
from sdk_adapter import LIMITS, PIN, TTL, ZERO, CommandLoop

ort.disable_telemetry_events()
torch.set_num_threads(1)
SIM = Path(os.environ["WBC_ROOT"]) / "upstream/decoupled_wbc/sim2mujoco"
ASSETS = SIM / "resources/robots/g1"
spec = importlib.util.spec_from_file_location(
    "upstream", SIM / "scripts/run_mujoco_gear_wbc.py"
)
upstream = importlib.util.module_from_spec(spec)
spec.loader.exec_module(upstream)
upstream.CONFIG_PATH = str(ASSETS)


class Controller(upstream.GearWbcController):
    """Keep upstream observation, PD, ONNX target calculation and physics stepping."""

    def keyboard_listener(self, *args):
        pass

    def load_config(self, path):
        config = super().load_config(path)
        config["xml_path"] = os.environ["SCENE"]
        # The upstream demo's wall-clock timeout must not count IPC waits.
        config["simulation_duration"] = math.inf
        for key, label in (("policy_path", "Balance"), ("walk_policy_path", "Walk")):
            config[key] = str(ASSETS / f"policy/GR00T-WholeBodyControl-{label}.onnx")
        return config

    def load_onnx_policy(self, path):
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = opts.inter_op_num_threads = 1
        session = ort.InferenceSession(
            path, sess_options=opts, providers=["CPUExecutionProvider"]
        )
        key = session.get_inputs()[0].name
        return lambda x: torch.from_numpy(session.run(None, {key: x.numpy()})[0])


class Service:
    """Replace the upstream viewer with a single-client control and telemetry channel."""

    def __init__(self, sim, requests, responses):
        self.sim = sim
        self.m = sim.model
        self.d = sim.data
        if self.m.opt.timestep != 0.005 or sim.config["control_decimation"] != 4:
            raise RuntimeError("Expected 200 Hz physics and 50 Hz policy")
        self.actor = None
        if people.body_groups(self.m):
            self.actor = people
        elif cart.body_id(self.m) is not None:
            self.actor = cart
        self.motion_trigger = None
        self.floor = self.m.geom("ldt_ground__slab").id
        self.pelvis = self.m.body("pelvis").id
        self.feet = [
            self.m.body(side + "_ankle_roll_link").id for side in ("left", "right")
        ]
        self.loop = CommandLoop()
        self.requests, self.responses = requests, responses
        self.rows = []
        self.controls = []
        self.unexpected = set()
        self.contact = np.zeros(2, dtype=bool)
        self.frames = []
        self.remaining = 0
        self.stopped = None
        self.fallen = False
        self.done = False
        self.cmd = ZERO
        self.initial = self.d.qpos.copy()
        self.rpc_log = Path("requests.jsonl").open("w", buffering=1)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.rpc_log.close()
        return False

    def send(self, record):
        self.responses.write(
            json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n"
        )
        self.responses.flush()

    def reply(self):
        self.send(
            dict(
                t=self.sim.counter / 200.0,
                qpos=self.d.qpos.tolist(),
                qvel=self.d.qvel.tolist(),
                frames=self.frames,
                motion_trigger=self.motion_trigger,
                cart_trigger=self.motion_trigger if self.actor is cart else None,
                unexpected_contact=sorted(self.unexpected),
                fallen=self.fallen,
            )
        )
        self.frames = []

    def accept(self, req):
        if not isinstance(req, dict) or set(req) - {"cmd", "steps", "stop"}:
            raise ValueError("Supported fields are cmd, steps, stop")
        steps = req.get("steps", 20)
        stop = req.get("stop", False)
        cmd = req.get("cmd", ZERO)
        if type(steps) is not int or steps < 0 or steps > 10000 or steps % 4:
            raise ValueError("steps must be a multiple of four from 0 to 10000")
        if type(stop) is not bool:
            raise ValueError("stop must be boolean")
        if (
            not isinstance(cmd, (tuple, list))
            or len(cmd) != 3
            or not all(type(x) in (float, int) and math.isfinite(x) for x in cmd)
        ):
            raise ValueError("Expected three finite command components")
        self.rpc_log.write(
            json.dumps(dict(t=self.sim.counter / 200.0, request=req)) + "\n"
        )
        self.cmd = cmd
        self.remaining = steps
        if stop:
            self.stopped = self.d.time
            self.sim.control_dict["loco_cmd"][:] = self.loop.stop(self.d.time)
        if not steps:
            self.complete_request()

    def is_running(self):
        while not self.remaining:
            if self.done:
                return False
            line = self.requests.readline()
            if not line:
                self.loop.stop(self.d.time)
                if self.rows:
                    self.save()
                return False
            try:
                self.accept(json.loads(line))
            except (ValueError, OverflowError) as error:
                self.send({"error": str(error)})
        if self.sim.counter % 4 == 0 and self.stopped is None:
            delivered = self.loop.request(self.d.time, self.cmd)
            if self.loop.last_result != "sent":
                raise RuntimeError("Simulated FSM gate rejected command")
            self.sim.control_dict["loco_cmd"][:] = delivered
        if self.actor:
            if self.motion_trigger is None and self.cmd[0] > 0.01:
                self.motion_trigger = self.sim.counter / 200.0
                Path("cart.json" if self.actor is cart else "people.json").write_text(
                    json.dumps(self.actor.scenario(self.motion_trigger))
                )
            self.actor.place(self.d, self.d.time, self.motion_trigger)
        return True

    def sync(self):
        self.controls.append(self.d.ctrl.copy())
        self.frames.append(self.d.qpos.tolist())
        self.fallen |= bool(self.d.qpos[2] < 0.48)
        for c in self.d.contact:
            a, b = map(int, c.geom)
            ba, bb = (int(self.m.geom_bodyid[g]) for g in (a, b))
            if (ba >= self.pelvis) == (bb >= self.pelvis):
                continue
            if ba >= self.pelvis:
                a, b, ba, bb = b, a, bb, ba
            if a == self.floor and bb in self.feet:
                self.contact[self.feet.index(bb)] = True
            else:
                self.unexpected.add((self.m.geom(a).name, self.m.body(bb).name))
        if self.sim.counter % 4 == 0:
            self.rows.append(
                (
                    self.d.time,
                    self.d.qpos.copy(),
                    self.d.qvel.copy(),
                    self.sim.control_dict["loco_cmd"].copy(),
                    self.contact.copy(),
                )
            )
            self.contact[:] = False
        if self.actor is people and (self.unexpected or self.fallen):
            # Do not drive a kinematic pedestrian through the robot while
            # waiting for the next 100 ms request or the standing interval.
            self.loop.stop(self.d.time)
            failure = dict(
                passed=False,
                step=self.sim.counter,
                step_start_s=round(self.d.time - self.m.opt.timestep, 6),
                scenario=people.scenario(self.motion_trigger),
                unexpected_contact=sorted(self.unexpected),
                fallen=self.fallen,
            )
            Path("failure.json").write_text(json.dumps(failure, indent=2) + "\n")
            self.reply()
            raise SystemExit("Pedestrian simulation stopped at first failed step")
        self.remaining -= 1
        if not self.remaining:
            self.complete_request()

    def complete_request(self):
        if self.stopped is not None:
            self.save()
            self.done = True
        self.reply()

    def save(self):
        if not self.rows:
            return
        t, q, v, cmd, contact = [np.array(x) for x in zip(*self.rows)]
        dist = np.linalg.norm(np.diff(q[:, :2], axis=0), axis=1)
        progress = np.r_[0.0, np.cumsum(dist)]
        angles = Rotation.from_quat(q[:, [4, 5, 6, 3]]).as_euler("xyz")
        yaw = np.unwrap(angles[:, 2])
        nonzero = np.flatnonzero(np.any(cmd != 0, axis=1))
        i0 = max(0, int(nonzero[0]) - 1) if len(nonzero) else 0
        delta = yaw[-1] - yaw[i0]
        result = dict(
            physics="MuJoCo " + mj.__version__,
            model="lab_full 1.2.0 + G1 29DoF",
            duration=t[-1],
            sim_steps=self.sim.counter,
            output_frames=len(t),
            pelvis_path_m=progress[-1],
            start_time=t[i0],
            start=q[i0, :2].tolist(),
            end=q[-1, :2].tolist(),
            stopped=self.stopped,
            fallen=self.fallen,
            end_distance_to_start_m=float(np.linalg.norm(q[-1, :2] - q[i0, :2])),
            yaw_error_deg=float(np.rad2deg(np.arctan2(np.sin(delta), np.cos(delta)))),
            turn_deg=float(np.rad2deg(delta)),
            pelvis_min_height_m=q[:, 2].min(),
            max_roll_pitch_deg=np.rad2deg(abs(angles[:, :2]).max(axis=0)).tolist(),
            foot_landings=np.sum(contact[1:] & ~contact[:-1], axis=0).tolist(),
            unexpected_contact=sorted(self.unexpected),
            unitree=dict(
                sdk_pin=PIN,
                fsm=self.loop.bus.fsm,
                limits=LIMITS,
                command_duration_s=TTL,
                max_abs_cmd=np.max(abs(cmd), axis=0).tolist(),
                update_hz=50,
                counts=dict(self.loop.bus.count),
            ),
        )
        Path("walk.json").write_text(json.dumps(result, indent=2))
        Path("walk.rpc.jsonl").write_text(
            "".join(json.dumps(r) + "\n" for r in self.loop.bus.trace)
        )
        # No precomputed path is supplied for interactive requests.
        np.savez_compressed(
            "walk.npz",
            time=t,
            qpos=q,
            qvel=v,
            cmd=cmd,
            contact=contact,
            progress=progress,
            ctrl_200hz=np.array(self.controls),
            reference=np.empty((0, 3)),
            initial_qpos=self.initial,
        )


def main():
    sim = Controller(str(ASSETS))
    mj.mj_forward(sim.model, sim.data)
    for name in ("response.fifo", "request.fifo"):
        try:
            os.mkfifo(name, mode=0o600)
        except FileExistsError:
            if not stat.S_ISFIFO(os.lstat(name).st_mode):
                raise RuntimeError(f"{name} is not a FIFO")
    print(
        "Simulator ready. Open request.fifo for writing, then response.fifo for reading.",
        flush=True,
    )
    with open("request.fifo", "r") as inp, open("response.fifo", "w") as out:
        service = Service(sim, inp, out)
        upstream.mujoco.viewer.launch_passive = lambda *args: service
        sim.run()


if __name__ == "__main__":
    main()
