"""Smoke-test a new step service with stationary IMU warmup and two short walks."""

import json
import sys
import time
from pathlib import Path

import numpy as np

work = Path(sys.argv[1])
deadline = time.monotonic() + 30
while not (work / "request.fifo").is_fifo():
    if time.monotonic() >= deadline:
        raise TimeoutError("No simulator request FIFO")
    time.sleep(0.1)

with (work / "request.fifo").open("w") as tx, (work / "response.fifo").open("r") as rx:

    def call(**request):
        tx.write(json.dumps(request) + "\n")
        tx.flush()
        response = json.loads(rx.readline())
        assert "error" not in response, response
        assert not response["fallen"] and not response["unexpected_contact"]
        assert len(response["frames"]) == request["steps"]
        if response["frames"]:
            assert response["qpos"] == response["frames"][-1]
        return response

    assert call(steps=0)["t"] == 0.0
    warm = call(cmd=[0, 0, 0], steps=1000)
    assert warm["t"] == 5.0
    still = call(cmd=[0, 0, 0], steps=400)
    frame_std = np.std(np.asarray(still["frames"])[:, :3], axis=0)
    assert np.max(frame_std) < 0.001
    x = still["qpos"][0]
    strides = []
    for _ in range(2):
        for _ in range(15):
            call(cmd=[0.30, 0, 0], steps=20)
        pause = call(cmd=[0, 0, 0], steps=400)
        strides.append(pause["qpos"][0] - x)
        assert strides[-1] > 0.15
        x = pause["qpos"][0]
    final = call(stop=True, steps=400)
    assert final["t"] == 16.0

rec = dict(np.load(work / "walk.npz"))
assert rec["time"].shape == (800,) and rec["ctrl_200hz"].shape == (3200, 29)
np.testing.assert_array_equal(rec["qpos"][-1], final["qpos"])
print(
    json.dumps(
        {
            "duration": final["t"],
            "forward_travel_m": strides,
            "pelvis_stationary_std_m": frame_std.tolist(),
        },
        indent=2,
    )
)
