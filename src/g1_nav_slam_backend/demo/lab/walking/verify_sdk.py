"""Cross-check the in-memory Unitree RPC log against commands consumed by the policy."""

import json
import re
from collections import Counter
from pathlib import Path

import numpy as np

rows = [json.loads(line) for line in Path("walk.rpc.jsonl").read_text().splitlines()]
cfg = json.loads(Path("walk.json").read_text())["unitree"]
samples = dict(np.load("walk.npz"))
counts = Counter(row["api"] for row in rows)
assert set(counts) == {7001, 7105}
assert counts[7001] == cfg["counts"]["GetFsmId"]
assert counts[7105] == cfg["counts"]["SetVelocity"]
assert cfg["counts"]["StopMove"] == 1
assert rows[0]["api"] == 7001
assert all(r["data"]["data"] == 500 for r in rows if r["api"] == 7001)
assert rows[-2]["parameters"] == dict(velocity=[0, 0, 0], duration=1.0)
assert rows[-1]["parameters"] == dict(velocity=[0, 0, 0], duration=0.35)
assert rows[-2]["time"] == rows[-1]["time"]
pairs = list(zip(rows[1:-2:2], rows[2:-2:2]))
for fsm, vel in pairs:
    assert fsm["api"] == 7001 and vel["api"] == 7105
    assert fsm["time"] == vel["time"]
    assert vel["parameters"]["duration"] == cfg["command_duration_s"]
    assert np.all(np.abs(vel["parameters"]["velocity"]) <= cfg["limits"])
# The simulation controller uses the last accepted velocity on the next tick.
times = np.array([v["time"] for _, v in pairs])
expected = np.zeros_like(samples["cmd"])
expected[1 : 1 + len(pairs)] = [v["parameters"]["velocity"] for _, v in pairs]
np.testing.assert_array_equal(samples["cmd"], expected)
np.testing.assert_allclose(np.diff(times), 0.02, atol=1e-12)
np.testing.assert_array_equal(samples["time"][: len(times)], times)
calls = []
for name in ["self_test.net", "walk.net"]:
    calls.extend(
        line
        for line in Path(name).read_text().splitlines()
        if not re.match(r"^\s*\d+\s+--- SIG[A-Z]+ ", line)
    )
assert not calls, calls
print(
    json.dumps(
        dict(
            api_counts=counts,
            simulated_fsm_ids=[500],
            velocity_pairs=len(pairs),
            cmd_samples_checked=len(expected),
            max_command_mismatch=0.0,
            sdk_update_hz=round(1 / np.median(np.diff(times)), 6),
            last_stop_s=rows[-1]["time"],
            network_syscalls=len(calls),
        ),
        indent=2,
    )
)
