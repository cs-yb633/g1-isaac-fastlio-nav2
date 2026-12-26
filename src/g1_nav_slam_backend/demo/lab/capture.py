"""Simulate local body-frame LiDAR scans in the furnished lab, from a 50 Hz physics trace."""

import argparse
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from scipy.spatial.transform import Rotation


def simulate(scene, walk, twin, output, extrinsics):
    sys.path.insert(0, str(twin.resolve()))
    from labtwin.rays import cast_many

    model = mj.MjModel.from_xml_path(str(scene))
    data = mj.MjData(model)
    trace = np.load(walk)
    config = yaml.safe_load(extrinsics.read_text())["profiles"][
        "g1_29dof_rev_1_0_inverted"
    ]
    sensor = np.array([config[k] for k in ("x", "y", "z")])
    # The G1 MJCF places the torso origin 44 mm above the root at neutral.
    torso_offset = sensor - [0.0, 0.0, 0.044]
    lens = Rotation.from_euler("xyz", [config[k] for k in ("roll", "pitch", "yaw")])
    rng = np.random.default_rng(20261226)
    t, xyz, quats, clouds, counts = [], [], [], [], []
    assert np.isclose(np.median(np.diff(trace["time"])), 0.02)
    for i in range(4, len(trace["time"]), 5):
        data.qpos[:] = trace["qpos"][i]
        mj.mj_forward(model, data)
        torso = data.body("torso_link")
        body = Rotation.from_matrix(torso.xmat.reshape(3, 3))
        origin = torso.xpos + body.apply(torso_offset)
        # One instantaneous, de-skewed scan. Approximate inverted scanner FOV.
        n = 12800
        azimuth = np.arange(n) * (np.pi * (3 - np.sqrt(5.0))) + rng.uniform(
            0, 2 * np.pi
        )
        elevation = np.deg2rad(np.linspace(-7, 52, n))
        directions = lens.apply(
            np.column_stack(
                [
                    np.cos(azimuth) * np.cos(elevation),
                    np.sin(azimuth) * np.cos(elevation),
                    np.sin(elevation),
                ]
            )
        )
        # The G1 visual and collision groups are 3/4. Only lab surfaces (0)
        # return ranges. Glass occludes rays, decoration and robot are masked.
        ranges, _ = cast_many(model, data, origin, body.apply(directions), cutoff=8.0)
        keep = np.isfinite(ranges) & (ranges > 0.45)
        ranges = ranges[keep] + rng.normal(0.0, 0.008, keep.sum())
        cloud = (directions[keep] * ranges[:, None]).astype(np.float32)
        clouds.append(cloud)
        counts.append(len(cloud))
        xyz.append(origin)
        quats.append(body.as_quat())
        t.append((i + 1) * 0.02)
    t = np.asarray(t)
    truth = np.asarray(xyz)
    truth[:, :2] -= truth[0, :2]
    # Explicit odometry fault injection for the T1 backend. No FAST-LIO
    # frontend or physical sensor recordings are used in this experiment.
    odom = truth.copy()
    odom[:, :2] += (t - t[0])[:, None] * np.array([0.008, -0.006])
    odom[:, :2] += np.vstack(
        (
            np.zeros((1, 2)),
            np.cumsum(rng.normal(0, 0.0006, size=(len(t) - 1, 2)), axis=0),
        )
    )
    np.savez(
        output,
        time=t,
        truth=truth,
        quat=quats,
        odom=odom,
        points=np.concatenate(clouds),
        offsets=np.r_[0, np.cumsum(counts)],
    )
    print(
        "scans",
        len(t),
        "total returns",
        sum(counts),
        "mean",
        np.mean(counts),
        "z range",
        truth[:, 2].min(),
        truth[:, 2].max(),
        flush=True,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("scene", "walk", "twin", "output"):
        p.add_argument(name, type=Path)
    p.add_argument(
        "--extrinsics",
        type=Path,
        default=Path("src/g1_nav_bringup/config/g1_extrinsics.yaml"),
    )
    simulate(**vars(p.parse_args()))
