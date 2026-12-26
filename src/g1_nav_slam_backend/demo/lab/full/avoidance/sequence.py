"""Render the verified cart run from its first plan through the arrival acknowledgement."""

import argparse
import json
import subprocess
from pathlib import Path

import cart
import cv2
import numpy as np
from inset import Inset
from routes import Routes
from survey_cam import View


def shot(r):
    x, y, _ = r.pose
    if x < 0.90 and y > -0.32:
        return ([-1.25, -2.7, 2.98], [1.14, 0.15, 0.54], 45)
    if x < 2.25:
        return ([0.58, -2.68, 3.36], [1.15, -0.68, 0.21], 49)
    return ([3.42, -3.34, 1.98], [2.58, -0.97, 0.61], 49)


def render(root, out, report, speed=1.0, draft=False):
    out.mkdir(exist_ok=True, parents=True)
    view = View(root)
    r = Routes(root, view.world, report)
    panel = Inset(root)
    first = int(np.searchsorted(view.t, r.begin))
    ids = first + np.floor(np.arange(len(view.t)) * speed * 2 + 1e-8).astype(int)
    ids = ids[ids < len(view.t)]
    ids = ids[view.t[ids] <= r.arrival + 1.9]
    print(
        "first, reroute, reached, last",
        r.begin,
        r.change,
        r.arrival,
        view.t[ids[-1]],
        flush=True,
    )
    if draft:
        selection = np.unique(
            np.r_[0, 20, 47, 65, np.linspace(90, len(ids) - 1, 20).astype(int)]
        )
        tiles = []
    else:
        selection = np.arange(len(ids))
        enc = subprocess.Popen(
            [
                "ffmpeg",
                "-nostdin",
                "-loglevel",
                "error",
                "-y",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "rgb24",
                "-s",
                "1600x900",
                "-r",
                "25",
                "-i",
                "-",
                "-an",
                "-c:v",
                "libx264",
                "-preset",
                "fast",
                "-threads",
                "6",
                "-crf",
                "16",
                "-g",
                "50",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(out / "avoidance.mp4"),
            ],
            stdin=subprocess.PIPE,
        )
    events = {}
    try:
        for j in selection:
            i = ids[j]
            t = view.t[i]
            r.at(t)
            cart.place(view.data, t, r.trigger)
            view.sample(i)
            view.aim(*shot(r))
            r.floor(view)
            img = panel.overlay(view.r.render(), r, speed)
            events.setdefault(r.status, round(t, 3))
            if draft:
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                cv2.imwrite(
                    str(out / f"draft{j:04d}.jpg"), bgr, [cv2.IMWRITE_JPEG_QUALITY, 96]
                )
                tile = cv2.resize(bgr, (496, 279), interpolation=cv2.INTER_AREA)
                cv2.putText(
                    tile, f"{t:.1f}", (225, 28), 0, 0.57, (0, 150, 255), 2, cv2.LINE_AA
                )
                tiles.append(tile)
            else:
                enc.stdin.write(img.tobytes())
                if j % 100 == 0:
                    print(j, len(ids), flush=True)
    finally:
        view.close()
        if not draft:
            enc.stdin.close()
            if enc.wait():
                raise RuntimeError("Encoding failed")
    print(events, flush=True)
    if draft:
        cv2.imwrite(
            str(out / "story.jpg"),
            np.vstack([np.hstack(tiles[i : i + 4]) for i in range(0, len(tiles), 4)]),
        )
    else:
        meta = {
            "events": events,
            "speed": speed,
            "first_s": float(view.t[ids[0]]),
            "last_s": float(view.t[ids[-1]]),
            "frames": len(ids),
        }
        (out / "sequence.json").write_text(json.dumps(meta, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--draft", action="store_true")
    args = parser.parse_args()
    render(args.root, args.output, args.report, args.speed, args.draft)
