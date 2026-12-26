"""Offline, single-run G1 walking test in full furnished lab. No root manipulation."""

import os

os.environ.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", PYNPUT_BACKEND="dummy")
import importlib.util
import json
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np
import onnxruntime as ort
import torch
from scipy.spatial.transform import Rotation
from sdk_adapter import LIMITS, PIN, TTL, CommandLoop

ort.disable_telemetry_events()
torch.set_num_threads(1)
D = Path(os.environ["WBC_ROOT"]) / "upstream/decoupled_wbc/sim2mujoco"
G = D / "resources/robots/g1"
spec = importlib.util.spec_from_file_location(
    "demo", D / "scripts/run_mujoco_gear_wbc.py"
)
demo = importlib.util.module_from_spec(spec)
spec.loader.exec_module(demo)
demo.CONFIG_PATH = str(G)


class Sim(demo.GearWbcController):
    def keyboard_listener(self, *args):
        pass

    def load_config(self, path):
        config = super().load_config(path)
        config["xml_path"] = os.environ.get("SCENE", "scene.xml")
        for key, label in [("policy_path", "Balance"), ("walk_policy_path", "Walk")]:
            config[key] = str(G / f"policy/GR00T-WholeBodyControl-{label}.onnx")
        return config

    def load_onnx_policy(self, path):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        sess = ort.InferenceSession(
            path, sess_options=options, providers=["CPUExecutionProvider"]
        )
        key = sess.get_inputs()[0].name
        return lambda x: torch.from_numpy(sess.run(None, {key: x.numpy()})[0])


# Clockwise racetrack. The initial position is the surveyed lane origin.
SETTLE = float(os.environ.get("G1_SETTLE_SEC", "1.8"))
X, Y = 5.7341, 1.9369642
R = 1.24
L = 2.20
total = 2 * L + 2 * np.pi * R


def path(s):
    if s < L:
        return X + s, Y, 0.0
    s -= L
    if s < np.pi * R:
        return X + L + R * np.sin(s / R), Y - R + R * np.cos(s / R), -s / R
    s -= np.pi * R
    if s < L:
        return X + L - s, Y - 2 * R, -np.pi
    s -= L
    if s < np.pi * R:
        return X - R * np.sin(s / R), Y - R - R * np.cos(s / R), -np.pi - s / R
    return X + s - np.pi * R, Y, -2 * np.pi


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


arc = np.arange(-0.2, total + 0.51, 0.005)
poses = np.array([path(s) for s in arc])


class Driver:
    """Use the simulated pelvis pose to track the centerline and stop after one lap."""

    def __init__(self):
        self.s = 0.0
        self.stopped = None

    def step(self, q, t):
        pos = q[:2]
        w, x, y, z = q[3:7]
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        use = np.flatnonzero(np.abs(arc - self.s) < 0.35)
        idx = use[np.argmin(np.sum((poses[use, :2] - pos) ** 2, axis=1))]
        self.s = arc[idx]
        x0, y0, psi = poses[idx]
        err = np.dot(pos - [x0, y0], [-np.sin(psi), np.cos(psi)])
        remain = total - self.s
        if t < SETTLE:
            return np.zeros(3)
        if self.stopped is None and remain < 0.065:
            self.stopped = t
        if self.stopped is not None:
            return np.zeros(3)
        speed = min(0.35, 0.23 + 0.80 * remain)
        yaw_delta = wrap(path(self.s + 0.22)[2] - psi)
        turn = np.clip(
            1.45 * wrap(psi - yaw) + speed * yaw_delta / 0.22 - 0.60 * err, -0.55, 0.55
        )
        return np.array([speed, np.clip(-1.45 * err, -0.15, 0.15), turn])


t0 = time.perf_counter()
sim = Sim(str(G))
m, d = sim.model, sim.data
mj.mj_forward(m, d)
driver = Driver()
loop = CommandLoop()
floor = m.geom(os.environ.get("FLOOR", "ldt_ground__slab")).id
pelvis = m.body("pelvis").id
torso = m.body("torso_link").id
feet = [m.body(side + "_ankle_roll_link").id for side in ["left", "right"]]
print("ready", floor, pelvis, torso, feet, flush=True)


class Recorder:
    """Headless policy callback. Only the decoded SDK response drives the next tick."""

    def __init__(self):
        self.rows = []
        self.unexpected = set()
        self.contact = np.zeros(2, bool)
        self.ctrl = []

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def is_running(self):
        return (
            d.time < 55.0
            and d.qpos[2] > 0.48
            and (driver.stopped is None or d.time < driver.stopped + 2.0)
        )

    def sync(self):
        self.ctrl.append(d.ctrl.copy())
        for contact in d.contact:
            g1, g2 = map(int, contact.geom)
            b1, b2 = (int(m.geom_bodyid[g]) for g in (g1, g2))
            if (b1 >= pelvis) == (b2 >= pelvis):
                continue
            if b1 >= pelvis:
                g1, g2, b1, b2 = g2, g1, b2, b1
            if g1 == floor and b2 in feet:
                self.contact[feet.index(b2)] = True
            else:
                self.unexpected.add((m.geom(g1).name, m.body(b2).name))
        if sim.counter % 4 == 0:
            self.rows.append(
                (
                    d.time,
                    d.qpos.copy(),
                    d.qvel.copy(),
                    sim.control_dict["loco_cmd"].copy(),
                    self.contact.copy(),
                    driver.s,
                )
            )
            if sim.counter % 400 == 0:
                print(
                    round(d.time, 2),
                    np.round(d.qpos[:3], 3),
                    np.round(sim.control_dict["loco_cmd"], 3),
                    round(driver.s, 3),
                    len(self.unexpected),
                    flush=True,
                )
            self.contact[:] = False
            requested = driver.step(d.qpos, d.time)
            if driver.stopped == d.time:
                delivered = loop.stop(d.time)
            elif driver.stopped is None:
                delivered = loop.request(d.time, requested)
                if loop.last_result != "sent":
                    raise RuntimeError("Rejected simulated command")
            else:
                loop.bus.now = d.time
                delivered = loop.bus.read()
            sim.control_dict["loco_cmd"][:] = delivered


rec = Recorder()
demo.mujoco.viewer.launch_passive = lambda *a: rec
sim.run()
t, q, v, cmd, contact, progress = [np.array(x) for x in zip(*rec.rows)]
angles = Rotation.from_quat(q[:, [4, 5, 6, 3]]).as_euler("xyz")
yaw = np.unwrap(angles[:, 2])
i0 = np.argmin(np.abs(t - SETTLE))
result = dict(
    physics="MuJoCo " + mj.__version__,
    model="lab_full 1.2.0 + G1 29DoF",
    wall_sec=time.perf_counter() - t0,
    duration=t[-1],
    sim_steps=sim.counter,
    output_frames=len(t),
    nominal_length_m=total,
    progress_m=progress[-1],
    pelvis_path_m=float(np.linalg.norm(np.diff(q[:, :2], axis=0), axis=1).sum()),
    end_distance_to_start_m=float(np.linalg.norm(q[-1, :2] - q[i0, :2])),
    end_distance_to_lane_origin_m=float(np.linalg.norm(q[-1, :2] - [X, Y])),
    yaw_error_deg=float(np.rad2deg(wrap(yaw[-1] - yaw[i0]))),
    turn_deg=float(np.rad2deg(yaw[-1] - yaw[i0])),
    pelvis_min_height_m=float(q[:, 2].min()),
    max_roll_pitch_deg=np.rad2deg(abs(angles[:, :2]).max(axis=0)).tolist(),
    foot_landings=np.sum(contact[1:] & ~contact[:-1], axis=0).tolist(),
    unexpected_contact=sorted(rec.unexpected),
    start=q[i0, :2].tolist(),
    end=q[-1, :2].tolist(),
    stopped=driver.stopped,
    bounds=[q[:, :2].min(axis=0).tolist(), q[:, :2].max(axis=0).tolist()],
)
result["unitree"] = dict(
    sdk_pin=PIN,
    sender="LocoCommandSink + UnitreeLocoBackend",
    receiver="LocoClient + in-process IDL transport",
    fsm=loop.bus.fsm,
    limits=LIMITS,
    command_duration_s=TTL,
    max_abs_cmd=np.max(abs(cmd), axis=0).tolist(),
    update_hz=1 / np.median(np.diff(t)),
    counts=dict(loop.bus.count),
)
print(json.dumps(result, indent=2))
name = sys.argv[1] if len(sys.argv) > 1 else "walk"
Path(name + ".json").write_text(json.dumps(result, indent=2))
np.savez_compressed(
    name + ".npz",
    time=t,
    qpos=q,
    qvel=v,
    cmd=cmd,
    contact=contact,
    progress=progress,
    ctrl_200hz=np.array(rec.ctrl),
    reference=poses,
)

Path(name + ".rpc.jsonl").write_text(
    "".join(json.dumps(x) + "\n" for x in loop.bus.trace)
)
