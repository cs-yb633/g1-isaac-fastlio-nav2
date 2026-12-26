"""Render the measured MuJoCo trajectory. The estimator display is independent of this pass."""

import argparse
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np

LAB = Path(os.environ.get("LAB_DEMO", Path(__file__).resolve().parent.parent))
os.environ.setdefault("MUJOCO_GL", "egl")
sys.path.insert(0, str(LAB))
import mujoco as mj
from camera import Camera
from film import SHOTS, params

cv2.setNumThreads(1)


def sample_indices(t, begin, speed):
    if begin >= t[-1]:
        raise ValueError("Empty motion interval")
    video_times = begin + np.arange(0, t[-1] - begin + 1e-6, speed / 25.0)
    return np.searchsorted(t, video_times + 1.0e-7, side="right") - 1


def avoid_occlusion(cam, ids, shots, start):
    """Choose one constant angle correction per shot to preserve camera continuity."""
    mj.mj_forward(cam.m, cam.d)
    groups = np.asarray([1, 1, 1, 0, 0, 0], dtype=np.uint8)
    geomid = np.zeros(1, np.int32)
    edges = np.asarray([x[0] for x in SHOTS])
    labels = (
        np.searchsorted(
            edges, (cam.t[ids] - start + 1.0e-5) / (cam.t[-1] - start), side="right"
        )
        - 1
    )

    def occluded(i, setting):
        pan, dist, height = setting[:3]
        az = cam.yaw[i] + np.deg2rad(pan)
        eye = np.array(
            [cam.xy[i, 0] - dist * np.cos(az), cam.xy[i, 1] - dist * np.sin(az), height]
        )
        for h in (0.25, 0.75, 1.24):
            target = np.array([*cam.q[i, :2], h])
            ray = target - eye
            length = np.linalg.norm(ray)
            hit = mj.mj_ray(cam.m, cam.d, eye, ray / length, groups, 1, -1, geomid)
            if 0 <= hit < length - 0.1:
                return True
        return False

    for cut in np.unique(labels):
        positions = np.flatnonzero(labels == cut)
        candidates = [np.zeros(6)]
        for offset in (25, -25, 50, -50, 80, -80, 130, -130, 180):
            candidates.append(np.array([offset, 0, 0, 0, 0, 0]))
        for offset in (0, 45, -45, 90, -90, 135, -135, 180):
            candidates.append(np.array([offset, -0.4, 0.7, 0, 4, 0]))
        best = len(positions) + 1
        correction = None
        for delta in candidates:
            failures = 0
            for j in positions:
                failures += int(occluded(ids[j], shots[j] + delta))
                if failures >= best:
                    break
            if failures < best:
                best = failures
                correction = delta
            if not best:
                break
        for j in positions:
            shots[j] = shots[j] + correction
        print(
            "shot",
            int(cut),
            "offset",
            correction.tolist(),
            "blocked",
            best,
            "/",
            len(positions),
            flush=True,
        )


def render(args):
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    cam = Camera(
        args.scene or (args.run / "scene.xml"),
        args.run / "walk.npz",
        640 if args.draft else 1600,
    )
    ids = sample_indices(cam.t, args.start, args.speed)
    if min(ids) < 0:
        raise ValueError("Start before motion")
    shots = [
        params((cam.t[i] - args.start + 1.0e-5) / (cam.t[-1] - args.start)) for i in ids
    ]
    if args.adaptive:
        avoid_occlusion(cam, ids, shots, args.start)
    selection = np.arange(len(ids))
    if args.draft:
        selection = np.round(np.linspace(0, len(ids) - 1, 56)).astype(int)
    try:
        thumbs = []
        for j in selection:
            img = cam.shot(ids[j], *shots[j])[:, :, ::-1]
            if args.draft:
                small = cv2.resize(img, (232, 130), interpolation=cv2.INTER_AREA)
                cv2.putText(
                    small,
                    f"{cam.t[ids[j]]:.1f}",
                    (5, 18),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,
                    (0, 160, 255),
                    1,
                    cv2.LINE_AA,
                )
                thumbs.append(small)
            else:
                if not cv2.imwrite(
                    str(out / f"{j:05d}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 97]
                ):
                    raise OSError("Frame write failed")
                if j % 100 == 0:
                    print("render", j, len(ids), flush=True)
        if args.draft:
            cv2.imwrite(
                str(out / "draft.jpg"),
                np.vstack(
                    [np.hstack(thumbs[j : j + 7]) for j in range(0, len(thumbs), 7)]
                ),
            )
        else:
            (out / "frames.json").write_text(
                json.dumps({"speed": args.speed, "t": cam.t[ids].tolist()})
            )
    finally:
        cam.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--scene", type=Path)
    parser.add_argument("--start", type=float, default=5.0)
    parser.add_argument("--speed", type=float, default=1.5)
    parser.add_argument("--adaptive", action="store_true")
    parser.add_argument("--draft", action="store_true")
    render(parser.parse_args())
