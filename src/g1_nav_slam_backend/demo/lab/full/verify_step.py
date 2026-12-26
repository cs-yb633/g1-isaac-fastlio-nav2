"""Check the FIFO commands, SDK messages, network audit and physical replay."""

import json
import os
from collections import Counter
from pathlib import Path

import mujoco as mj
import numpy as np
from avoidance import cart
from pedestrians import people

summary = json.loads(Path("walk.json").read_text())
sdk = summary["unitree"]
samples = dict(np.load("walk.npz"))
requests = [
    json.loads(line) for line in Path("requests.jsonl").read_text().splitlines()
]
rpcs = [json.loads(line) for line in Path("walk.rpc.jsonl").read_text().splitlines()]
assert all(not Path(name).read_bytes() for name in ["walk.net", "self_test.net"])
tests = json.loads(Path("self_test.json").read_text())
assert all(
    tests[k]
    for k in ("clamp", "command_timeout", "watchdog", "rejected_nonwalking", "stop")
)
counts = Counter(row["api"] for row in rpcs)
assert set(counts) == {7001, 7105}
assert counts[7001] == sdk["counts"]["GetFsmId"]
assert counts[7105] == sdk["counts"]["SetVelocity"]
assert sdk["counts"]["StopMove"] == 1 and rpcs[0]["api"] == 7001
assert all(row["data"]["data"] == 500 for row in rpcs if row["api"] == 7001)
assert [r["parameters"] for r in rpcs[-2:]] == [
    {"velocity": [0.0, 0.0, 0.0], "duration": ttl}
    for ttl in (1.0, sdk["command_duration_s"])
]
assert summary["stopped"] == rpcs[-1]["time"] == rpcs[-2]["time"]
pairs = list(zip(rpcs[1:-2:2], rpcs[2:-2:2]))
assert 2 * len(pairs) + 3 == len(rpcs)
issued = []
for row in requests:
    req = row["request"]
    assert abs(row["t"] - len(issued) * 0.02) < 1e-7
    value = np.clip(
        req.get("cmd", [0.0, 0.0, 0.0]), -np.array(sdk["limits"]), sdk["limits"]
    )
    if req.get("stop"):
        value = np.zeros(3)
    issued.extend([value] * (req.get("steps", 20) // 4))
assert len(issued) == len(samples["cmd"])
np.testing.assert_array_equal(
    np.asarray(issued, dtype=samples["cmd"].dtype), samples["cmd"]
)
for i, (fsm, velocity) in enumerate(pairs):
    assert fsm["api"] == 7001 and velocity["api"] == 7105
    assert fsm["time"] == velocity["time"] and abs(fsm["time"] - 0.02 * i) < 1e-7
    assert velocity["parameters"]["duration"] == sdk["command_duration_s"]
    assert velocity["parameters"]["velocity"] == issued[i].tolist()
assert not np.any(samples["cmd"][len(pairs) :])
model = mj.MjModel.from_xml_path(os.environ["SCENE"])
data = mj.MjData(model)
mj.mj_forward(model, data)
np.testing.assert_array_equal(data.qpos, samples["initial_qpos"])
assert len(samples["ctrl_200hz"]) == len(samples["time"]) * 4
actor = None
if people.body_groups(model):
    actor = people
    trigger = json.loads(Path("people.json").read_text())["trigger"]
elif cart.body_id(model) is not None:
    actor = cart
    trigger = json.loads(Path("cart.json").read_text())["trigger"]
max_error = np.zeros(3)
for i, ctrl in enumerate(samples["ctrl_200hz"]):
    if actor:
        actor.place(data, data.time, trigger)
    data.ctrl[:] = ctrl
    mj.mj_step(model, data)
    if i % 4 == 3:
        j = i // 4
        max_error = np.maximum(
            max_error,
            [
                abs(samples["time"][j] - data.time),
                np.max(abs(samples["qpos"][j] - data.qpos)),
                np.max(abs(samples["qvel"][j] - data.qvel)),
            ],
        )
assert not np.any(max_error)
print(
    json.dumps(
        dict(
            steps=len(samples["ctrl_200hz"]),
            frames=len(samples["time"]),
            api_counts=counts,
            rpc_velocity_pairs=len(pairs),
            physics_hz=200,
            sdk_update_hz=50,
            max_error_time_qpos_qvel=max_error.tolist(),
            network_syscalls=0,
            fallen=summary["fallen"],
            unexpected_contact=summary["unexpected_contact"],
        ),
        indent=2,
    )
)
