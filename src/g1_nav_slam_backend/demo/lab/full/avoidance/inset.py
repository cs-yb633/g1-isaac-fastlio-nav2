"""Readable instrument panel for a 1600 by 900 cart-avoidance replay."""

from functools import lru_cache

import cv2
import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont
from routes import CYAN, GOLD, INK, ORANGE, TEAL, WHITE

W, H = 1600, 900
MW, MH = 452, 314
SCALE = 78
CENTER = np.array([1.54, -0.06])
AA = cv2.LINE_AA


@lru_cache(None)
def face(sz):
    return ImageFont.truetype("DejaVuSans-Bold.ttf", sz)


def text(ctx, x, y, words, sz, colour=WHITE, anchor="lm"):
    ctx.text((x, y), words, font=face(sz), fill=colour, anchor=anchor)


def pixels(p):
    return np.rint((np.array(p) - CENTER) * [SCALE, -SCALE] + [MW / 2, MH / 2]).astype(
        np.int32
    )


def background(folder):
    grid = folder / "grid"
    cfg = yaml.safe_load((grid / "map.yaml").read_text())
    cells = cv2.imread(str(grid / cfg["image"]), cv2.IMREAD_GRAYSCALE)
    if cfg["origin"][2] or cells is None:
        raise ValueError("Unsupported map")
    v, u = np.indices((MH, MW))
    x = (u - MW / 2) / SCALE + CENTER[0]
    y = (MH / 2 - v) / SCALE + CENTER[1]
    i = np.floor((x - cfg["origin"][0]) / cfg["resolution"]).astype(int)
    j = (
        cells.shape[0]
        - 1
        - np.floor((y - cfg["origin"][1]) / cfg["resolution"]).astype(int)
    )
    raster = cells[j, i]
    img = np.full((MH, MW, 3), [10, 25, 38], np.uint8)
    img[raster > 230] = (18, 40, 56)
    img[raster < 45] = (69, 99, 116)
    x0, y0 = pixels([0, 0])
    img[:, x0 % SCALE :: SCALE, :] += np.uint8([12, 21, 22])
    img[y0 % SCALE :: SCALE, :, :] += np.uint8([12, 21, 22])
    return img


def draw_path(img, xy, color, width):
    if len(xy) < 2:
        return
    track = pixels(xy)
    cv2.polylines(img, [track], False, INK, width + 3, AA)
    cv2.polylines(img, [track], False, color, width, AA)


class Inset:
    def __init__(self, root):
        self.bg = background(root)
        self.template = Image.new("RGBA", (MW + 4, MH + 112))
        d = ImageDraw.Draw(self.template)
        d.rounded_rectangle(
            (0, 0, MW + 3, MH + 111), 19, INK, outline=(154, 188, 198, 255), width=2
        )
        d.ellipse((20, 20, 34, 34), fill=TEAL)
        text(d, 44, 27, "LiDAR", 23)
        d.rounded_rectangle((153, 19, 169, 35), 2, fill=ORANGE)
        text(d, 180, 27, "SIM", 23)
        text(d, MW - 125, 27, "1 m", 21, (188, 216, 228), "rm")
        d.line(
            [
                (MW - 99, 22),
                (MW - 99, 31),
                (MW - 99 + SCALE, 31),
                (MW - 99 + SCALE, 22),
            ],
            fill=WHITE,
            width=3,
        )
        y = MH + 82
        for x, color, label in [
            (20, WHITE, "Initial"),
            (174, CYAN, "Plan"),
            (306, GOLD, "Track"),
        ]:
            if label == "Initial":
                for start in (x, x + 20):
                    d.line((start, y, start + 12, y), fill=color, width=4)
            else:
                d.line((x, y, x + 31, y), fill=color, width=6)
            text(d, x + 40, y, label, 23, color)
        g = np.linspace(0, 1, 172)[:, None, None] ** 1.44
        self.fade = (1 - 0.95 * g).astype("float32")
        self.shadow = (g * [4, 12, 18]).astype("float32")

    def mini(self, r):
        b = self.bg.copy()
        if r.show_original:
            for line in r.dashes:
                draw_path(b, line, WHITE, 3)
        if not r.arrived:
            draw_path(b, r.plan, CYAN, 6)
        draw_path(b, r.track, GOLD, 5)
        box = pixels(r.box)
        cv2.fillConvexPoly(b, box, ORANGE, AA)
        cv2.polylines(b, [box], True, INK, 4, AA)
        cv2.line(
            b,
            tuple((box[0] + box[1]) // 2),
            tuple((box[2] + box[3]) // 2),
            (203, 79, 21),
            3,
            AA,
        )
        # Only measured LaserScan endpoints are green, the orange footprint is the
        # scripted scene object for visual reference and never enters navigation.
        for p in pixels(r.hits):
            if 0 <= p[0] < MW and 0 <= p[1] < MH:
                cv2.circle(b, tuple(p), 4, INK, -1, AA)
                cv2.circle(b, tuple(p), 2, TEAL, -1, AA)
        goal = tuple(pixels(r.goal))
        cv2.circle(b, goal, 14, INK, -1, AA)
        cv2.circle(b, goal, 11, TEAL, 3, AA)
        cv2.circle(b, goal, 4, TEAL, -1, AA)
        x, y, a = r.pose
        c, s = np.cos(a), np.sin(a)
        p = (
            (
                np.array([[19, 0], [-14, 13], [-8, 0], [-14, -13]])
                @ np.array([[c, -s], [-s, -c]])
                + pixels([x, y])
            )
            .round()
            .astype(np.int32)
        )
        cv2.polylines(b, [p], True, INK, 7, AA)
        cv2.fillPoly(b, [p], GOLD, AA)
        panel = self.template.copy()
        panel.paste(Image.fromarray(b), (2, 53))
        return panel

    def overlay(self, frame, r, speed):
        frame[-172:] = (frame[-172:] * self.fade + self.shadow).astype("uint8")
        out = Image.fromarray(frame)
        mini = self.mini(r)
        out.paste(mini, (26, 24), mini)
        d = ImageDraw.Draw(out)
        d.rounded_rectangle((W - 295, 24, W - 26, 84), 16, INK)
        text(d, W - 271, 54, "MuJoCo", 27)
        text(d, W - 50, 54, f"{speed:g}×", 27, TEAL, "rm")
        d.line([(40, 787), (40, 868)], fill=r.accent, width=7)
        text(d, 67, 796, "UNITREE G1    /    NAV2", 24, r.accent)
        text(d, 65, 847, r.status, 47)
        if r.arrived:
            text(d, W - 455, 796, "MIN. CLEARANCE", 22, TEAL, "mm")
            text(d, W - 455, 846, f"{r.clearance:.2f} m", 46, WHITE, "mm")
        text(
            d,
            W - 45,
            796,
            "EST. GOAL ERROR" if r.arrived else "TO GOAL",
            22,
            TEAL if r.arrived else WHITE,
            "rm",
        )
        dist = r.final_error if r.arrived else r.dist
        text(d, W - 43, 846, f"{dist:.2f} m", 46, WHITE, "rm")
        return np.asarray(out)
