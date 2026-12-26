"""Reintegrate recorded motor torques from the initial state, without any pose input."""

import json
import os
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np

base = Path(os.environ["LAB_XML"])
m = mj.MjModel.from_xml_path("scene.xml")
original = mj.MjModel.from_xml_path(str(base))
assert m.nq == 36 and m.nv == 35 and m.nu == 29
assert original.ngeom == 3342
for field in (
    "geom_contype",
    "geom_conaffinity",
    "geom_type",
    "geom_size",
    "geom_pos",
    "geom_quat",
    "geom_group",
    "geom_friction",
    "geom_bodyid",
    "body_pos",
    "body_quat",
):
    reference = getattr(original, field)
    np.testing.assert_array_equal(getattr(m, field)[: len(reference)], reference)
for i in range(original.ngeom):
    assert m.geom(i).name == original.geom(i).name

d = mj.MjData(m)
mj.mj_forward(m, d)
log = dict(np.load("walk.npz"))
walk = json.loads(Path("walk.json").read_text())
assert walk["stopped"] is not None and walk["duration"] >= walk["stopped"] + 1.99
assert walk["end_distance_to_start_m"] < 0.10 and not walk["unexpected_contact"]
assert abs(walk["turn_deg"] + 360) < 10
errors = []
ncontacts = 0
pairs = set()
for idx, ctrl in enumerate(log["ctrl_200hz"], 1):
    d.ctrl[:] = ctrl
    mj.mj_step(m, d)
    for con in d.contact:
        g0, g1 = sorted(map(int, con.geom))
        if g0 < original.ngeom <= g1:
            ncontacts += 1
            pairs.add((m.geom(g0).name, m.body(m.geom_bodyid[g1]).name))
    if idx % 4 == 0:
        k = idx // 4 - 1
        errors.append(
            [
                abs(d.time - log["time"][k]),
                np.max(abs(d.qpos - log["qpos"][k])),
                np.max(abs(d.qvel - log["qvel"][k])),
            ]
        )
assert len(errors) == len(log["time"])
assert np.max(errors) == 0
assert pairs == {
    ("ldt_ground__slab", side + "_ankle_roll_link") for side in ("left", "right")
}
summary = dict(
    mujoco=mj.__version__,
    steps=len(log["ctrl_200hz"]),
    frames=len(errors),
    original_lab_geoms_preserved=original.ngeom,
    contact_pairs=sorted(pairs),
    robot_lab_contacts=ncontacts,
    max_error_time_qpos_qvel=np.max(errors, axis=0).tolist(),
    solver="MuJoCo libccd",
    hashes={
        Path(f).name: sha256(Path(f).read_bytes()).hexdigest()
        for f in [base, "scene.xml", "walk.npz"]
    },
)
print(json.dumps(summary, indent=2))
