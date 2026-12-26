"""Render the exact simulated trajectory. Cut between continuous tracking cameras."""

import sys
import time
from pathlib import Path

import cv2
import numpy as np

from camera import Camera

# Camera azimuth relative to heading, range, altitude, aim height, vertical FOV, lead.
SHOTS = [
    (0.0, (153, 2.24, 1.10, 0.74, 46, -0.06), (108, 2.43, 1.32, 0.76, 44, 0.02)),
    (0.166, (5, 2.41, 1.58, 0.78, 45, 0.17), (43, 2.32, 1.7, 0.77, 45, 0.18)),
    (0.324, (101, 2.50, 1.42, 0.76, 42, 0.04), (138, 2.38, 1.02, 0.77, 45, 0.06)),
    (0.505, (60, 2.42, 2.63, 0.58, 44, 0.22), (26, 2.33, 1.67, 0.76, 46, 0.22)),
    (0.695, (162, 2.33, 1.03, 0.72, 44, -0.06), (106, 2.28, 1.23, 0.75, 46, 0.05)),
    (0.87, (-20, 2.15, 1.31, 0.82, 48, 0.12), (42, 2.78, 2.13, 0.59, 42, 0.20)),
]


def params(progress):
    j = max(i for i, s in enumerate(SHOTS) if progress >= s[0])
    a, p, q = SHOTS[j]
    b = SHOTS[j + 1][0] if j + 1 < len(SHOTS) else 1.0
    u = np.clip((progress - a) / (b - a), 0, 1)
    u = 0.22 * u + 0.78 * u * u * (3 - 2 * u)
    return (1 - u) * np.array(p) + u * np.array(q)


def render(motion, folder, draft=False):
    folder.mkdir(exist_ok=True)
    cam = Camera(motion / "scene.xml", motion / "walk.npz", 640 if draft else 1600)
    start = time.monotonic()
    frames = np.arange(1, len(cam.t), 2)
    ids = np.round(np.linspace(0, len(frames) - 1, 63)).astype(int)
    tiles = []
    try:
        for k in ids if draft else range(len(frames)):
            i = frames[k]
            image = cam.shot(i, *params(cam.t[i] / cam.t[-1]))[:, :, ::-1]
            if draft or k in ids:
                shown = cv2.resize(image, (244, 137), interpolation=cv2.INTER_AREA)
                cv2.putText(
                    shown,
                    str(round(cam.t[i], 1)),
                    (4, 15),
                    0,
                    0.48,
                    (0, 70, 244),
                    1,
                    cv2.LINE_AA,
                )
                tiles.append(shown)
            if not draft:
                if not cv2.imwrite(
                    str(folder / f"{k:04d}.jpg"), image, [cv2.IMWRITE_JPEG_QUALITY, 97]
                ):
                    raise IOError(folder)
                if k % 150 == 0:
                    print(
                        "frames",
                        k,
                        "sec",
                        round(time.monotonic() - start, 2),
                        flush=True,
                    )
    finally:
        cam.close()
    cv2.imwrite(
        str(folder) + ".jpg",
        np.vstack([np.hstack(tiles[j : j + 7]) for j in range(0, len(tiles), 7)]),
    )


if __name__ == "__main__":
    render(Path(sys.argv[1]), Path(sys.argv[2]), "--draft" in sys.argv)
