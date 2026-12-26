"""Make a synchronized inset from the history of published PGO paths, using no future scans."""

import json
import subprocess
import sys
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation

W, H = 1600, 900
MW, MH = 344, 246
S = 26.0
WHITE = (248, 251, 255)
MINT = (95, 244, 205)
AMBER = (255, 195, 76)
NAVY = (9, 22, 33)
cv2.setNumThreads(1)


@lru_cache(None)
def font(sz, face="normal"):
    if face == "mono":
        return ImageFont.truetype(
            "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", sz
        )
    if face == "latin":
        return ImageFont.truetype(
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", sz
        )
    weight = "Bold" if face == "bold" else "Medium"
    return ImageFont.truetype(
        "/usr/share/fonts/opentype/noto/NotoSansCJK-" + weight + ".ttc", sz, index=2
    )


def text(draw, x, y, words, size, face="normal", col=WHITE, anchor="lm"):
    draw.text((x, y), words, font=font(size, face), fill=col, anchor=anchor)


def rot(a):
    return np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])


def uv(xy):
    return np.rint((xy - [0.55, -0.8]) * [S, -S] + [MW / 2, MH / 2]).astype("int32")


class Map:
    def __init__(self, folder, scans):
        self.history = json.loads((folder / "history.json").read_text())
        self.summary = json.loads((folder / "summary.json").read_text())
        self.times = np.array([r["time"] for r in self.history])
        self.xy = []
        self.raw = []
        for i, t in enumerate(self.times):
            d = folder / "keyframes" / f"{i:08d}"
            meta = json.loads((d / "pose.json").read_text())
            assert abs(meta["stamp_sec"] - t) < 1e-6
            self.raw.append(meta["pose"])
            pts = np.frombuffer(
                (d / "cloud.pcd").read_bytes().split(b"DATA binary\n", 1)[1], "<f4"
            ).reshape(-1, 3)
            z = pts[:, 2] + meta["z"]
            self.xy.append(pts[(z > 0.09) & (z < 2.2), :2])
        self.raw = np.array(self.raw)
        src = np.load(scans)
        self.t = src["time"]
        self.odo = src["odom"][:, :2]
        self.yaw = Rotation.from_quat(src["quat"]).as_euler("xyz")[:, 2]
        self.local = src["points"]
        self.offset = src["offsets"]
        self.att = Rotation.from_quat(src["quat"])
        self.h = src["odom"][:, 2]
        self.last = -1
        self.base = None

    def rebuild(self, n):
        self.last = n
        xy = np.zeros((MH, MW), np.uint8)
        newest = xy.copy()
        self.poses = np.asarray(self.history[n - 1]["poses"]) if n else np.zeros((0, 3))
        assert len(self.poses) == n
        for j, (x, y, a) in enumerate(self.poses):
            px = uv(self.xy[j] @ rot(a) + [x, y])
            u, v = px.T
            good = (u >= 0) & (u < MW) & (v >= 0) & (v < MH)
            xy[v[good], u[good]] = 255
            if j == n - 1:
                newest[v[good], u[good]] = 255
        bg = np.full((MH, MW, 3), NAVY, "uint8")
        xo, yo = uv(np.zeros(2))
        bg[:, xo % 26 :: 26] = (21, 41, 53)
        bg[yo % 26 :: 26, :] = (21, 41, 53)
        glow = cv2.GaussianBlur(xy, (5, 5), 1.2)
        bg = cv2.add(
            bg, (glow[:, :, None] * np.array([0.09, 0.31, 0.35])).astype("uint8")
        )
        bg[xy > 0] = (77, 176, 191)
        bg[newest > 0] = (125, 233, 222)
        self.base = bg

    def panel(self, t):
        n = int(np.searchsorted(self.times, t + 1e-6, "right"))
        if n != self.last:
            self.rebuild(n)
        bg = self.base.copy()
        loops = self.history[n - 1]["loops"] if n else 0
        if n:
            i = max(0, np.searchsorted(self.t, t + 1.0e-6, "right") - 1)
            delta = self.poses[-1, 2] - self.raw[n - 1, 2]
            now = self.poses[-1, :2] + (self.odo[i] - self.raw[n - 1, :2]) @ rot(delta)
            yaw = self.yaw[i] + delta
            # Latest 10 Hz returns are rendered at the last corrected odometric pose.
            raw = self.att[i].apply(self.local[self.offset[i] : self.offset[i + 1]])
            active = (raw[:, 2] + self.h[i] > 0.09) & (raw[:, 2] + self.h[i] < 2.2)
            u, v = uv(raw[active, :2] @ rot(delta) + now).T
            good = (u >= 0) & (u < MW) & (v >= 0) & (v < MH)
            bg[v[good], u[good]] = MINT
            track = uv(np.vstack([self.poses[:, :2], now]))
            cv2.polylines(bg, [track], False, (64, 42, 26), 5, cv2.LINE_AA)
            cv2.polylines(bg, [track], False, AMBER, 3, cv2.LINE_AA)
            cv2.circle(bg, tuple(track[0]), 5, WHITE, -1, cv2.LINE_AA)
            cv2.circle(bg, tuple(track[0]), 3, NAVY, -1, cv2.LINE_AA)
            arrow = uv(
                np.array([[0.49, 0], [-0.32, 0.28], [-0.22, 0], [-0.32, -0.28]])
                @ rot(yaw)
                + now
            )
            cv2.polylines(bg, [arrow], True, NAVY, 4, cv2.LINE_AA)
            cv2.fillPoly(bg, [arrow], (255, 217, 117), cv2.LINE_AA)
        card = Image.new("RGBA", (MW + 2, MH + 79), (0, 0, 0, 0))
        dr = ImageDraw.Draw(card)
        dr.rounded_rectangle(
            (0, 0, MW + 1, MH + 78),
            radius=17,
            fill=(8, 20, 31, 243),
            outline=(158, 197, 206, 160),
        )
        dr.ellipse((17, 17, 26, 26), fill=MINT)
        text(dr, 36, 20, "点云建图", 19, "bold")
        text(dr, MW - 16, 22, "T1   /   PGO", 15, "mono", MINT, "rm")
        card.paste(Image.fromarray(bg), (1, 43))
        # Scale bar uses the pixel/metre ratio of the inset.
        dr.rounded_rectangle((10, MH + 11, 105, MH + 36), 5, fill=(6, 19, 28, 230))
        dr.line(
            [(17, MH + 21), (17, MH + 26), (69, MH + 26), (69, MH + 21)],
            fill=WHITE,
            width=2,
        )
        text(dr, 76, MH + 23, "2 m", 13, "mono")
        text(dr, 16, MH + 59, f"{n:02d}  关键帧", 17, "normal")
        text(
            dr,
            MW - 16,
            MH + 59,
            f"{loops:02d}  回环约束",
            17,
            "normal",
            MINT if loops else (195, 210, 218),
            "rm",
        )
        return card, loops


class Overlay:
    def __init__(self, folder, scans, motion):
        self.map = Map(folder, scans)
        self.motion = np.load(motion / "walk.npz")
        self.ts = self.motion["time"]
        self.progress = np.maximum.accumulate(np.maximum(self.motion["progress"], 0.0))
        self.duration = self.ts[-1]
        self.summary = self.map.summary
        x = np.linspace(0, 1, 160).reshape(-1, 1, 1)
        self.fade = (0.84 * x**1.42).astype("float32")
        self.shade = np.array([5.0, 14.0, 22.0], dtype="float32")

    def paint(self, pic, i):
        t = self.ts[i]
        img = pic.copy()
        img[-160:] = (img[-160:] * (1 - self.fade) + self.shade * self.fade).astype(
            "uint8"
        )
        frame = Image.fromarray(img)
        dr = ImageDraw.Draw(frame)
        panel, loops = self.map.panel(t)
        frame.paste(panel, (32, 30), panel)
        dr.line([(39, 798), (39, 864)], fill=MINT, width=5)
        text(dr, 59, 817, "Unitree G1   /   实验室回环建图", 31, "bold")
        text(dr, 60, 858, "MUJOCO   /   UNITREE SDK2   /   ROS 2", 17, "mono", MINT)
        # Do not present final metrics while the corresponding run is still in progress.
        if t >= self.map.times[-1] and loops:
            a = self.summary["ate_raw_m"] * 100
            b = self.summary["ate_pgo_m"] * 100
            text(
                dr,
                W - 40,
                818,
                f"关键帧轨迹误差   {a:.1f} cm  →  {b:.1f} cm",
                29,
                "bold",
                WHITE,
                "rm",
            )
            text(
                dr,
                W - 40,
                858,
                "XY ATE RMSE   /   SIMULATED ODOMETRY DRIFT",
                16,
                "mono",
                MINT,
                "rm",
            )
        else:
            stage = "回环优化" if loops else ("沿线建图" if t >= 1.8 else "初始化")
            text(dr, W - 40, 819, stage, 27, "bold", WHITE, "rm")
            text(
                dr,
                W - 40,
                857,
                f"{self.progress[i]:05.2f} m    /    {t:05.2f} s",
                20,
                "mono",
                WHITE,
                "rm",
            )
        dr.rectangle((0, H - 5, W, H), fill=(34, 55, 66))
        dr.rectangle((0, H - 5, int(W * t / self.duration), H), fill=MINT)
        return frame


def encode(folder, scans, motion, frames, out):
    hud = Overlay(folder, scans, motion)
    enc = subprocess.Popen(
        [
            "ffmpeg",
            "-hide_banner",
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
            "-vcodec",
            "libx264",
            "-crf",
            "17",
            "-preset",
            "fast",
            "-threads",
            "8",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(out),
        ],
        stdin=subprocess.PIPE,
    )
    n = len(hud.ts) // 2
    for j in range(n):
        image = cv2.imread(str(frames / f"{j:04d}.jpg"))
        canvas = hud.paint(cv2.cvtColor(image, cv2.COLOR_BGR2RGB), j * 2 + 1)
        enc.stdin.write(canvas.tobytes())
        if j in (10, n // 4, n // 2, 3 * n // 4, n - 1):
            canvas.save("screen" + str(j) + ".jpg", quality=96)
    for _ in range(55):
        enc.stdin.write(canvas.tobytes())
    enc.stdin.close()
    if enc.wait():
        raise RuntimeError("ffmpeg failed")


if __name__ == "__main__":
    encode(*map(Path, sys.argv[1:]))
