"""Generate timed scans and IMU samples from dynamics, independent of ROS localization."""

import json
import os
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from avoidance import cart
from pedestrians import people
from scipy.spatial.transform import Rotation as R


def integrate(folder):
    model = mj.MjModel.from_xml_path(str(folder / "scene.xml"))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    log = np.load(folder / "walk.npz")
    states = [data.qpos.copy()]
    for ctrl in log["ctrl_200hz"]:
        data.ctrl[:] = ctrl
        mj.mj_step(model, data)
        states.append(data.qpos.copy())
    states = np.array(states)
    np.testing.assert_array_equal(states[4::4], log["qpos"])
    np.save(folder / "states.npy", states)


class Sensors:
    def __init__(self, folder, scene, initial):
        sys.path.insert(0, os.environ["LAB_TWIN"])
        from labtwin.rays import cast_many

        self.cast = cast_many
        cfg = Path(os.environ["NAV_WS"]) / "src/g1_nav_bringup/config"
        ext = yaml.safe_load((cfg / "g1_extrinsics.yaml").read_text())["profiles"][
            "g1_29dof_rev_1_0_inverted"
        ]
        self.arm = np.array([ext[k] for k in ("x", "y", "z")]) - [0.0, 0.0, 0.044]
        self.mount = R.from_euler("xyz", [ext[k] for k in ("roll", "pitch", "yaw")])
        lio = yaml.safe_load((cfg / "fast_lio_mid360.yaml").read_text())["/**"][
            "ros__parameters"
        ]
        self.offset = np.array(lio["mapping"]["extrinsic_T"])
        self.model = mj.MjModel.from_xml_path(str(scene))
        self.data = mj.MjData(self.model)
        self.cart_id = cart.body_id(self.model)
        groups = people.body_groups(self.model)
        self.people_labels = None
        if groups:
            self.people_labels = np.array(
                [groups.get(int(i), -1) for i in self.model.geom_bodyid]
            )
        self.hits = []
        self.folder = folder
        self.rng = np.random.default_rng(721)
        self.last = [self.pose(q) for q in initial[-2:]]
        self.truth = []
        self.n = 320
        i = np.arange(self.n)
        el = np.deg2rad(-7 + 59 * (i + 0.5) / self.n)
        az = i * np.pi * (3 - np.sqrt(5))
        self.beams = np.column_stack(
            (np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el))
        )

    def pose(self, q):
        self.data.qpos[:] = q
        mj.mj_kinematics(self.model, self.data)
        body = self.data.body("torso_link")
        r = R.from_matrix(body.xmat.copy().reshape(3, 3))
        return body.xpos.copy() + r.apply(self.arm), (r * self.mount).as_quat()

    def scan(self, index, frames, trigger=None):
        assert len(frames) == 20
        poses = self.last + [self.pose(row) for row in frames]
        self.last = poses[-2:]
        lens = np.array([p[0] for p in poses])
        rot = R.from_quat([p[1] for p in poses])
        imu = lens - rot.apply(self.offset)
        # Centered differences at t0 .. t0+95 ms. Keep a full sample of look-ahead.
        dt = 0.005
        gyro = (rot[:-2].inv() * rot[2:]).as_rotvec() / (2 * dt)
        specific = (
            rot[1:-1].inv().apply(np.diff(imu, n=2, axis=0) / dt**2 + [0, 0, 9.81])
        )
        gyro += self.rng.normal(0.0, 0.0003, gyro.shape)
        specific += self.rng.normal(0.0, 0.006, specific.shape)
        start = 5 + index * 0.1
        self.truth.append(
            [start + 0.095, *imu[-2], *rot[-2].as_quat(), *frames[-2, :3]]
        )
        hits = 0
        if self.people_labels is not None:
            hits = np.zeros(len(people.NAMES), dtype=int)
            people.place(self.data, start, trigger)
        if self.cart_id is not None:
            cart.place(self.data, start, trigger)
        mj.mj_forward(self.model, self.data)
        chunks = []
        for j in range(20):
            if (
                self.cart_id is not None
                and j
                and trigger is not None
                and start < trigger + cart.DELAY + cart.DURATION
            ):
                cart.place(self.data, start + j * dt, trigger)
                mj.mj_forward(self.model, self.data)
            if self.people_labels is not None and j and trigger is not None:
                people.place(self.data, start + j * dt, trigger)
                mj.mj_fwdPosition(self.model, self.data)
            rays = R.from_euler("z", self.rng.uniform(0, 2 * np.pi)).apply(self.beams)
            dist, ids = self.cast(
                self.model, self.data, lens[j + 1], rot[j + 1].apply(rays), cutoff=8.0
            )
            ok = np.isfinite(dist) & (dist > 0.45)
            if self.cart_id is not None:
                hits += int(
                    np.count_nonzero(self.model.geom_bodyid[ids[ok]] == self.cart_id)
                )
            if self.people_labels is not None:
                labels = self.people_labels[ids[ok]]
                hits += np.bincount(labels[labels >= 0], minlength=len(hits))
            ranges = dist[ok] + self.rng.normal(0.0, 0.006, ok.sum())
            chunks.append(
                np.column_stack((rays[ok] * ranges[:, None], np.full(len(ranges), j)))
            )
        # Geometry labels are only retained as counts for the offline audit.
        if self.cart_id is not None:
            self.hits.append(dict(t=start, hits=hits))
        if self.people_labels is not None:
            self.hits.append(dict(t=start, hits=hits.tolist()))
        points = np.vstack(chunks).astype("f4")
        np.savez(
            self.folder / f"{index:04d}.npz",
            t=start,
            imu=np.c_[gyro, specific],
            points=points,
        )
        return len(points)

    def finish(self):
        if self.hits:
            name = "cart_hits.json" if self.cart_id is not None else "people_hits.json"
            (self.folder.parent / name).write_text(json.dumps(self.hits))
        np.save(self.folder.parent / "evaluation_only.npy", np.array(self.truth))


def survey(folder):
    out = folder / "raw"
    out.mkdir(exist_ok=False)
    q = np.load(folder / "states.npy")
    sim = Sensors(out, folder / "scene.xml", q[999:1001])
    t0 = time.monotonic()
    count = 0
    for i in range((len(q) - 1001) // 20):
        count += sim.scan(i, q[1001 + i * 20 : 1021 + i * 20])
        if i % 50 == 0:
            print(i, count, round(time.monotonic() - t0, 2), flush=True)
    sim.finish()
    print("frames", i + 1, "returns", count)


def serve(folder, scene):
    out = folder / "raw"
    out.mkdir(exist_ok=False)
    for f in ("sense.in", "sense.out"):
        os.mkfifo(folder / f, 0o600)
    with (
        (folder / "request.fifo").open("w") as tx,
        (folder / "response.fifo").open() as rx,
    ):
        trigger = None
        failed = False

        def step(request):
            nonlocal trigger, failed
            print(json.dumps(request), file=tx, flush=True)
            state = json.loads(rx.readline())
            if state.get("fallen", True) or state.get("unexpected_contact", True):
                failed = True
                raise RuntimeError(
                    f"Failed physical step at {state.get('t')}: {state.get('unexpected_contact')}"
                )
            trigger = state.get("motion_trigger")
            return np.array(state["frames"])

        sample = step(dict(cmd=[0.0, 0.0, 0.0], steps=1000))
        sim = Sensors(out, scene, sample)
        with (
            (folder / "sense.in").open() as req,
            (folder / "sense.out").open("w") as ack,
        ):
            try:
                for i, line in enumerate(req):
                    cmd = json.loads(line)
                    if cmd is None:
                        break
                    frames = step(dict(cmd=cmd, steps=20))
                    sim.scan(i, frames, trigger)
                    print(i, file=ack, flush=True)
            finally:
                if not failed:
                    step(dict(stop=True, steps=400))
                sim.finish()


if __name__ == "__main__":
    mode = sys.argv[1]
    root = Path(sys.argv[2])
    if mode == "integrate":
        integrate(root)
    elif mode == "survey":
        survey(root)
    elif mode == "serve":
        serve(root, Path(sys.argv[3]))
    else:
        raise ValueError(mode)
