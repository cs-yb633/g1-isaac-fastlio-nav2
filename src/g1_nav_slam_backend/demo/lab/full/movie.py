"""Compose the two telemetry overlays from estimator data, with no access to ground truth."""

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy.spatial.transform import Rotation

sys.path.insert(
    0, str(Path(os.environ.get("LAB_DEMO", Path(__file__).resolve().parent.parent)))
)
from overlay import AMBER, MINT, NAVY, WHITE, rot, text

cv2.setNumThreads(1)
W, H = 1600, 900
MW, MH = 406, 274
SCALE = 32
GOAL = (255, 115, 101)
PLAN = (119, 207, 255)
ICE = (184, 207, 218)
BASE = (8, 21, 32)
AA = cv2.LINE_AA


def xy2px(xy):
    return np.rint(
        (np.asarray(xy) - [0.1, -1.2]) * [SCALE, -SCALE] + [MW / 2, MH / 2]
    ).astype(np.int32)


def grid_lines(img):
    x, y = xy2px([0, 0])
    img[:, x % SCALE :: SCALE] += np.array([7, 13, 15], np.uint8)
    img[y % SCALE :: SCALE, :] += np.array([7, 13, 15], np.uint8)


def trace(img, points, color, width=3):
    if len(points) < 2:
        return
    path = xy2px(points)
    cv2.polylines(img, [path], False, NAVY, width + 3, AA)
    cv2.polylines(img, [path], False, color, width, AA)


def arrow(img, pose):
    x, y, yaw = pose
    blade = xy2px(
        np.array([[0.45, 0], [-0.32, 0.28], [-0.18, 0], [-0.32, -0.28]]) @ rot(yaw)
        + [x, y]
    )
    cv2.polylines(img, [blade], True, NAVY, 6, AA)
    cv2.fillPoly(img, [blade], (255, 221, 127), AA)


def mark(img, xy, color, r=6):
    p = tuple(xy2px(xy))
    cv2.circle(img, p, r + 2, NAVY, -1, AA)
    cv2.circle(img, p, r, color, -1, AA)
    cv2.circle(img, p, r - 3, NAVY, -1, AA)


def card(bg, name, tag, items):
    image = Image.new("RGBA", (MW + 2, MH + 102))
    d = ImageDraw.Draw(image)
    d.rounded_rectangle(
        (0, 0, MW + 1, MH + 101), 17, (8, 20, 31, 248), outline=(170, 208, 218, 155)
    )
    d.ellipse((18, 21, 27, 30), fill=MINT)
    text(d, 39, 24, name, 21, "bold")
    text(d, MW - 18, 25, tag, 17, "mono", MINT, "rm")
    image.paste(Image.fromarray(bg), (1, 50))
    y = MH + 28
    d.rounded_rectangle((9, y - 14, 122, y + 14), 6, (6, 19, 28, 237))
    d.line(
        [(17, y - 2), (17, y + 3), (17 + 2 * SCALE, y + 3), (17 + 2 * SCALE, y - 2)],
        fill=WHITE,
        width=2,
    )
    text(d, 89, y, "2 m", 14, "mono", WHITE)
    for x, label, col, anchor in items:
        text(d, x, MH + 75, label, 18, "normal", col, anchor)
    return image


class Mapping:
    def __init__(self, root):
        folder = root / "pgo"
        self.summary = json.loads((folder / "summary.json").read_text())
        self.history = json.loads((folder / "history.json").read_text())
        self.ts = np.array([x["time"] for x in self.history])
        assert np.all(np.diff(self.ts) > 0)
        lio = np.loadtxt(root / "fastlio.csv", delimiter=",", skiprows=1)
        self.stamp = lio[:, 0]
        assert np.all(np.diff(self.stamp) > 0)
        level = Rotation.from_euler("xyz", self.summary["level_rpy"])
        yaw = (level * Rotation.from_quat(lio[:, 4:])).as_euler("xyz")[:, 2]
        self.odom = np.c_[level.apply(lio[:, 1:4])[:, :2], yaw]
        self.raw = []
        self.cloud = []
        for j, t in enumerate(self.ts):
            path = folder / "keyframes" / f"{j:08d}"
            meta = json.loads((path / "pose.json").read_text())
            assert (
                abs(meta["stamp_sec"] - t) < 1.0e-6
                and len(self.history[j]["poses"]) == j + 1
            )
            k = np.argmin(abs(self.stamp - t))
            np.testing.assert_allclose(self.odom[k], meta["pose"], atol=1.0e-5)
            self.raw.append(meta["pose"])
            pts = np.frombuffer(
                (path / "cloud.pcd").read_bytes().split(b"DATA binary\n", 1)[1], "<f4"
            ).reshape(-1, 3)
            z = pts[:, 2] + meta["z"]
            # Estimate ground from the first available scan only. This map's
            # vertical origin is the IMU at initialization, above the floor.
            if j == 0:
                self.floor = float(np.percentile(z, 20))
            self.cloud.append(
                pts[(z > self.floor + 0.12) & (z < self.floor + 2.10), :2]
            )
        self.raw = np.asarray(self.raw)
        self.last = -1

    def rebuild(self, n):
        self.last = n
        self.poses = np.asarray(self.history[n - 1]["poses"]) if n else np.empty((0, 3))
        density = np.zeros((MH, MW), np.uint16)
        newest = np.zeros((MH, MW), np.uint8)
        for j, (x, y, yaw) in enumerate(self.poses):
            u, v = xy2px(self.cloud[j] @ rot(yaw) + [x, y]).T
            ok = (u >= 0) & (u < MW) & (v >= 0) & (v < MH)
            np.add.at(density, (v[ok], u[ok]), 1)
            if j == n - 1:
                newest[v[ok], u[ok]] = 1
        bg = np.full((MH, MW, 3), BASE, np.uint8)
        grid_lines(bg)
        light = np.clip(np.sqrt(density.astype(float)) * 0.31, 0, 1)
        glow = cv2.GaussianBlur(light, (5, 5), 1.1)
        bg = cv2.add(
            bg,
            (
                light[:, :, None] * [75, 149, 156] + glow[:, :, None] * [12, 40, 49]
            ).astype(np.uint8),
        )
        bg[newest > 0] = (128, 244, 221)
        self.base = bg

    def render(self, t):
        # Never interpolate across future scans or render poses from later optimizations.
        n = int(np.searchsorted(self.ts, t + 1.0e-8, "right"))
        k = int(np.searchsorted(self.stamp, t + 1.0e-8, "right"))
        if n != self.last:
            self.rebuild(n)
        bg = self.base.copy()
        loops = self.history[n - 1]["loops"] if n else 0
        status = "激光与惯性初始化"
        if n:
            assert k > 0 and self.stamp[k - 1] <= t + 1.0e-8
            delta = self.poses[-1, 2] - self.raw[n - 1, 2]
            xy = self.poses[-1, :2] + (
                self.odom[k - 1, :2] - self.raw[n - 1, :2]
            ) @ rot(delta)
            yaw = self.odom[k - 1, 2] + delta
            trace(bg, np.vstack([self.poses[:, :2], xy]), AMBER)
            mark(bg, self.poses[0, :2], WHITE)
            if loops:
                cv2.circle(bg, tuple(xy2px(self.poses[0, :2])), 20, MINT, 2, AA)
            arrow(bg, (*xy, yaw))
            status = "激光惯性建图" if not loops else "回环约束已接入"
            if n == len(self.history) and loops:
                status = "位姿图优化完成"
        items = [
            (18, f"{n:02d}  关键帧", WHITE, "lm"),
            (MW - 17, f"{loops:02d}  回环约束", MINT if loops else ICE, "rm"),
        ]
        info = f"里程计  {k:03d} 帧     /     {t:05.2f} s"
        return card(bg, "累积点云", "FAST-LIO2  +  PGO", items), status, info


class Navigation:
    def __init__(self, run, grid):
        rows = [json.loads(l) for l in (run / "track.jsonl").read_text().splitlines()]
        self.times = np.array([r["t"] for r in rows])
        assert len(rows) and np.all(np.diff(self.times) > 0)
        self.poses = np.asarray([r["pose"] for r in rows])
        self.goals = []
        self.plans = []
        self.goal_ids = []
        goal = None
        plan = None
        count = 0
        for r in rows:
            if r["goal"] != goal:
                goal = r["goal"]
                plan = None
                if goal is not None:
                    count += 1
            if r["plan"] is not None:
                plan = np.asarray(r["plan"])
            self.goals.append(goal)
            self.goal_ids.append(count)
            self.plans.append(plan)
        result = json.loads((run / "result.json").read_text())
        self.arrivals = np.array([g["t"] for g in result["goals"] if g["status"] == 4])
        self.n_goals = len(result["goals"])
        cfg = yaml.safe_load((grid / "map.yaml").read_text())
        cells = cv2.imread(str(grid / cfg["image"]), cv2.IMREAD_GRAYSCALE)
        assert cfg["origin"][2] == 0.0 and cells is not None
        v, u = np.indices((MH, MW))
        # Direct resampling of Nav2's grid using its own origin and resolution.
        wx = (u - MW / 2) / SCALE + 0.1
        wy = (MH / 2 - v) / SCALE - 1.2
        ix = np.floor((wx - cfg["origin"][0]) / cfg["resolution"]).astype(int)
        iy = (
            cells.shape[0]
            - 1
            - np.floor((wy - cfg["origin"][1]) / cfg["resolution"]).astype(int)
        )
        valid = (ix >= 0) & (iy >= 0) & (ix < cells.shape[1]) & (iy < cells.shape[0])
        raster = np.full((MH, MW), 205, np.uint8)
        raster[valid] = cells[iy[valid], ix[valid]]
        img = np.full((MH, MW, 3), BASE, np.uint8)
        img[raster > 230] = (19, 49, 62)
        grid_lines(img)
        img[raster < 45] = (109, 203, 201)
        self.base = img

    def render(self, t):
        n = int(np.searchsorted(self.times, t + 1.0e-8, "right"))
        bg = self.base.copy()
        status = "定位初始化"
        info = f"{t:05.2f} s"
        done = int(np.searchsorted(self.arrivals, t + 1.0e-8, "right"))
        if n:
            pose = self.poses[n - 1]
            goal = self.goals[n - 1]
            plan = self.plans[n - 1]
            if goal is not None:
                if plan is not None and self.goal_ids[n - 1] > done:
                    trace(bg, plan, PLAN, 3)
                mark(bg, goal[:2], GOAL, 8)
                status = f"前往航点  {self.goal_ids[n - 1]:02d}"
                distance = np.linalg.norm(pose[:2] - goal[:2])
                info = f"距目标  {distance:.2f} m     /     {t:05.2f} s"
                if done == self.goal_ids[n - 1]:
                    status = f"已到达航点  {done:02d}"
                if done == self.n_goals and done:
                    status = f"{done} 个航点全部到达"
            else:
                status = "等待导航目标"
            trace(bg, self.poses[:n, :2], AMBER, 3)
            mark(bg, self.poses[0, :2], WHITE)
            arrow(bg, pose)
        items = [
            (18, "━  规划", PLAN, "lm"),
            (155, "━  定位", AMBER, "lm"),
            (MW - 16, "●  目标", GOAL, "rm"),
        ]
        return card(bg, "栅格导航", "Nav2  /  3D ICP", items), status, info


class Canvas:
    def __init__(self, layer, speed):
        self.layer = layer
        self.map_stage = isinstance(layer, Mapping)
        self.speed = speed
        alpha = 0.92 * np.linspace(0, 1, 184)[:, None, None] ** 1.34
        self.fade = (1 - alpha).astype("float32")
        self.bottom = (alpha * [4, 14, 23]).astype("float32")

    def paint(self, rgb, t, progress):
        card_layer, status, info = self.layer.render(t)
        rgb[-184:] = (rgb[-184:] * self.fade + self.bottom).astype("uint8")
        frame = Image.fromarray(rgb)
        frame.paste(card_layer, (32, 30), card_layer)
        d = ImageDraw.Draw(frame)
        title = (
            "Unitree G1    /    实验室回环建图"
            if self.map_stage
            else "Unitree G1    /    多航点自主导航"
        )
        sub = (
            "FAST-LIO2   /   SCAN CONTEXT   /   PGO"
            if self.map_stage
            else "FAST-LIO2   /   3D ICP   /   NAV2"
        )
        d.line([(39, 792), (39, 863)], fill=MINT, width=5)
        text(d, 60, 810, title, 32, "bold")
        text(d, 61, 854, sub, 18, "mono", MINT)
        text(d, W - 38, 810, status, 28, "bold", WHITE, "rm")
        text(d, W - 39, 854, info, 20, "normal", WHITE, "rm")
        d.rounded_rectangle((W - 288, 30, W - 32, 78), 13, fill=BASE)
        text(d, W - 269, 53, "MuJoCo 仿真", 20, "bold")
        text(d, W - 50, 54, f"{self.speed:g}×", 22, "latin", MINT, "rm")
        d.rectangle((0, H - 5, W, H), fill=(33, 53, 65))
        d.rectangle((0, H - 5, int(progress * W), H), fill=MINT)
        return frame


def produce(args):
    meta = json.loads((args.frames / "frames.json").read_text())
    times = meta["t"]
    layer = (
        Mapping(args.survey) if args.nav is None else Navigation(args.nav, args.grid)
    )
    canvas = Canvas(layer, meta["speed"])
    if args.preview:
        chosen = sorted(
            {
                0,
                8,
                len(times) // 4,
                len(times) // 2,
                3 * len(times) // 4,
                len(times) - 1,
            }
        )
    else:
        chosen = range(len(times))
        cmd = [
            "ffmpeg",
            "-v",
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
            "-threads",
            "6",
            "-preset",
            "fast",
            "-crf",
            "17",
            "-maxrate",
            "5300k",
            "-bufsize",
            "8000k",
            "-g",
            "50",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(args.output),
        ]
        enc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for j in chosen:
        pic = cv2.imread(str(args.frames / f"{j:05d}.jpg"))
        out = canvas.paint(
            cv2.cvtColor(pic, cv2.COLOR_BGR2RGB), times[j], (j + 1) / len(times)
        )
        if args.preview:
            out.save(args.frames / f"preview_{j:05d}.jpg", quality=96)
        else:
            enc.stdin.write(out.tobytes())
            if j % 100 == 0:
                print(j, len(times), flush=True)
    if not args.preview:
        enc.stdin.close()
        if enc.wait():
            raise RuntimeError("ffmpeg failed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("survey", type=Path)
    parser.add_argument("frames", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--nav", type=Path)
    parser.add_argument("--grid", type=Path)
    parser.add_argument("--preview", action="store_true")
    produce(parser.parse_args())
