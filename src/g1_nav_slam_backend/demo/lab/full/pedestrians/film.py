"""Offline raw MuJoCo replay with a map-frame view of scans, plans and motion."""

import argparse
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import people

# The camera and typography helpers live with the cart example.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "avoidance"))
from inset import CYAN, GOLD, TEAL
from people_panel import Panel
from survey_cam import View

cv2.setNumThreads(1)


def read(path):
    return json.loads(path.read_text())


class Run:
    """Associate only already available control and /scan messages to each frame."""

    def __init__(self, root, world, report):
        self.world = world
        nav = root / "nav"
        check = read(report or root / "pedestrians.json")
        cfg = read(nav / "people.json")
        self.trigger = cfg["trigger"]
        if cfg != json.loads(json.dumps(people.scenario(self.trigger))):
            raise ValueError("Actor definitions differ from the recorded run")
        with np.load(nav / "walk.npz") as data:
            self.commands = data["cmd"]
            if not np.allclose(np.diff(data["time"]), 0.02, atol=1.0e-8):
                raise ValueError("Expected 50 Hz physics recording")
        (goal,) = read(nav / "result.json")["goals"]
        self.arrival = goal["t"]
        self.error = goal["error_m"]
        self.goal = np.asarray(goal["goal"][:2])
        self.minimum = check["clearance"]["minimum_clearance_m"]
        if not (
            check["passed"]
            and self.minimum > 0
            and goal["status"] == 4
            and check["goal"]["time_s"] == self.arrival
            and check["goal"]["estimate_error_m"] == self.error
        ):
            raise ValueError("Expected matching successful replay and clearance check")
        self.responses = check["responses"]
        rows = [
            json.loads(line) for line in (nav / "track.jsonl").read_text().splitlines()
        ]
        self.stamps = np.asarray([row["t"] for row in rows])
        if not np.all(np.diff(self.stamps) > 0):
            raise ValueError("Unordered sensor data")
        self.poses = np.asarray([row["pose"] for row in rows])
        self.progress = np.maximum.accumulate(self.poses[:, 0])
        self.plans = []
        self.hits = []
        latest = None
        for i, row in enumerate(rows):
            x, y, a = self.poses[i]
            c, s = np.cos(a), np.sin(a)
            pts = np.asarray(row["scan_xy"], float).reshape(-1, 2)
            self.hits.append(pts @ np.array([[c, s], [-s, c]]) + [x, y])
            if row["plan"] is not None:
                if latest is None:
                    self.first = i
                latest = np.asarray(row["plan"])[:, :2]
            self.plans.append(latest)
        if latest is None:
            raise ValueError("No recorded Nav2 plans")
        self.begin = self.stamps[self.first]
        if self.begin != check["plans"]["original_plan_s"]:
            raise ValueError("Audit and /plan do not match")
        a = np.linspace(0, 2 * np.pi, 41)
        self.ring = self.goal + 0.18 * np.c_[np.cos(a), np.sin(a)]

    def current_state(self, t):
        if self.arrived:
            return "Goal reached", TEAL
        if t < self.trigger:
            return "Route planned", CYAN
        for response in self.responses:
            if response["slow_s"] <= t < response["resume_s"]:
                if abs(self.cmd[0]) > 0.01:
                    if response["stop_s"] is not None and t > response["stop_s"]:
                        return "Moving slowly", GOLD
                    return "Slowing down", GOLD
                if abs(self.cmd[2]) > 0.05:
                    return "Turning in place", GOLD
                return "Waiting", GOLD
        if (
            any(0 <= t - r["resume_s"] < 2 for r in self.responses)
            and self.cmd[0] > 0.01
        ):
            return "Moving again", TEAL
        if self.dist < 0.35:
            return "Approaching goal", TEAL
        if abs(self.cmd[0]) <= 0.01:
            return ("Turning in place" if abs(self.cmd[2]) > 0.05 else "Waiting"), GOLD
        return "Navigating", CYAN

    def at(self, t, i):
        j = int(np.searchsorted(self.stamps, t + 1.0e-8, side="right") - 1)
        if j < self.first:
            raise ValueError("No published route at this time")
        self.pose = self.poses[j]
        self.track = self.poses[self.first : j + 1, :2]
        self.scan = self.hits[j]
        self.plan = self.plans[j]
        self.progress_x = self.progress[j]
        # This is the actual command applied on the 50 Hz simulation side, not
        # the unconstrained controller output or a new message for the next tick.
        self.cmd = self.commands[i]
        self.arrived = t >= self.arrival
        self.dist = (
            self.error if self.arrived else np.linalg.norm(self.pose[:2] - self.goal)
        )
        # The recorded command produced the state at t over the preceding 20 ms.
        self.status = self.current_state(t - 0.02 + 1.0e-8)
        history = [
            people.positions(t - lag, self.trigger) for lag in np.linspace(0.50, 0, 7)
        ]
        self.actors = self.world.to_map(history).transpose(1, 0, 2)

    def annotate_floor(self, view):
        # These geoms are inserted into the viewer only, after the simulation.
        if not self.arrived:
            view.path(self.plan, (8, 155, 255), 0.057, 0.006)
        view.path(self.track, (255, 169, 8), 0.052, 0.009)
        view.path(self.ring, (15, 232, 146), 0.045, 0.012)


def shot(x):
    # Fixed lenses keep moving pedestrians, stopped and advancing G1, and the
    # on-floor route readable. Monotone progress prevents cuts from flickering.
    if x < 0.70:
        return ([-1.1, -2.51, 2.45], [0.94, -0.09, 0.56], 49)
    if x < 1.70:
        return ([0.40, -2.24, 2.11], [1.18, -0.20, 0.65], 50)
    if x < 2.31:
        return ([2.30, -1.45, 2.75], [1.84, -0.09, 0.57], 54)
    return ([4.16, -2.04, 1.44], [2.65, -0.22, 0.61], 49)


def encode(path):
    return subprocess.Popen(
        [
            "ffmpeg",
            "-nostdin",
            "-y",
            "-v",
            "error",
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
            "-threads",
            "6",
            "-crf",
            "16",
            "-preset",
            "fast",
            "-g",
            "50",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(path),
        ],
        stdin=subprocess.PIPE,
    )


def render(args):
    out = args.output
    out.mkdir(exist_ok=True, parents=True)
    v = View(args.root)
    enc = None
    try:
        r = Run(args.root, v.world, args.report)
        panel = Panel(args.root, people.NAMES)
        first = np.searchsorted(v.t, r.begin)
        last = np.searchsorted(v.t, r.arrival + 1.9)
        ids = np.arange(first, last, round(2 * args.speed))
        if not len(ids) or v.t[ids[-1]] < r.arrival:
            raise ValueError("Recording ends before the reported arrival")
        if args.draft:
            select = np.round(np.linspace(0, len(ids) - 1, 40)).astype(int)
            tiles = []
        else:
            select = np.arange(len(ids))
            enc = encode(out / "pedestrians.mp4")
        events = []
        for k in select:
            i = ids[k]
            t = v.t[i]
            r.at(t, i)
            people.place(v.data, t, r.trigger)
            v.sample(i)
            v.aim(*shot(r.progress_x))
            r.annotate_floor(v)
            rgb = panel.paint(v.r.render(), r, args.speed)
            if not events or events[-1][1] != r.status[0]:
                events.append([round(float(t), 3), r.status[0]])
            if args.draft:
                pic = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                if k in (0, len(ids) - 1):
                    cv2.imwrite(
                        str(out / f"preview_{k}.jpg"),
                        pic,
                        [cv2.IMWRITE_JPEG_QUALITY, 96],
                    )
                tile = cv2.resize(pic, (428, 240), interpolation=cv2.INTER_AREA)
                cv2.putText(
                    tile, f"{t:.1f}", (206, 24), 0, 0.52, (0, 155, 255), 2, cv2.LINE_AA
                )
                tiles.append(tile)
            else:
                enc.stdin.write(rgb.tobytes())
                if k % 100 == 0:
                    print(k, len(ids), flush=True)
        if args.draft:
            cv2.imwrite(
                str(out / "story.jpg"),
                np.vstack([np.hstack(tiles[k : k + 5]) for k in range(0, 40, 5)]),
            )
        else:
            details = {
                "events": events,
                "first_s": v.t[ids[0]],
                "last_s": v.t[ids[-1]],
                "frames": len(ids),
                "speed": args.speed,
            }
            (out / "sequence.json").write_text(json.dumps(details, indent=2) + "\n")
        print(events, flush=True)
    finally:
        v.close()
        if enc is not None:
            enc.stdin.close()
            if enc.wait():
                raise RuntimeError("Encoding failed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--report", type=Path)
    parser.add_argument(
        "--speed", type=float, choices=[1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0], default=1.0
    )
    parser.add_argument("--draft", action="store_true")
    render(parser.parse_args())
