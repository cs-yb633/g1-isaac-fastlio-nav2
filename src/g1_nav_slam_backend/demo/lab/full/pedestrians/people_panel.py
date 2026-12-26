"""Map-frame telemetry on the recorded crossing. Only dots from /scan are lidar returns."""

import cv2
import numpy as np
import yaml
from inset import CYAN, GOLD, INK, TEAL, WHITE, text
from PIL import Image, ImageDraw

W, H = 1600, 900
MW, MH = 444, 344
SCALE = 66
CENTER = np.array([1.68, -0.25])
COLOURS = {"coral": (255, 102, 74), "teal": (19, 185, 178), "violet": (173, 129, 255)}
HITS = (148, 255, 168)
AA = cv2.LINE_AA


def px(xy):
    return np.rint(
        (np.asarray(xy) - CENTER) * [SCALE, -SCALE] + [MW / 2, MH / 2]
    ).astype(np.int32)


def grid(root):
    folder = root / "grid"
    spec = yaml.safe_load((folder / "map.yaml").read_text())
    cells = cv2.imread(str(folder / spec["image"]), cv2.IMREAD_GRAYSCALE)
    if cells is None or spec["origin"][2]:
        raise ValueError("Expected the axis-aligned Nav2 map")
    y, x = np.indices((MH, MW))
    wx = (x - MW / 2) / SCALE + CENTER[0]
    wy = (MH / 2 - y) / SCALE + CENTER[1]
    i = np.floor((wx - spec["origin"][0]) / spec["resolution"]).astype(int)
    j = (
        cells.shape[0]
        - 1
        - np.floor((wy - spec["origin"][1]) / spec["resolution"]).astype(int)
    )
    ok = (i >= 0) & (i < cells.shape[1]) & (j >= 0) & (j < cells.shape[0])
    image = np.full((MH, MW), 205, np.uint8)
    image[ok] = cells[j[ok], i[ok]]
    base = np.full((MH, MW, 3), [10, 25, 38], np.uint8)
    base[image > 230] = (18, 40, 56)
    base[image < 45] = (69, 99, 116)
    x0, y0 = px([0, 0])
    base[:, x0 % SCALE :: SCALE] += np.uint8([12, 21, 22])
    base[y0 % SCALE :: SCALE] += np.uint8([12, 21, 22])
    return base


def path(image, p, color, width):
    if len(p) < 2:
        return
    v = px(p)
    cv2.polylines(image, [v], False, INK, width + 3, AA)
    cv2.polylines(image, [v], False, color, width, AA)


def person(b, xy, colour):
    # A small tail uses *earlier* scene positions only. The circle is the
    # center of a scripted actor, not a footprint inferred from the scan.
    points = px(xy)
    p = tuple(points[-1])
    cv2.polylines(b, [points], False, INK, 6, AA)
    cv2.polylines(b, [points], False, colour, 3, AA)
    cv2.circle(b, p, 11, INK, -1, AA)
    cv2.circle(b, p, 9, colour, -1, AA)
    cv2.circle(b, p, 3, WHITE, -1, AA)


class Panel:
    def __init__(self, root, names):
        self.background = grid(root)
        self.colours = [COLOURS[name] for name in names]
        self.template = Image.new("RGBA", (MW + 4, MH + 112))
        d = ImageDraw.Draw(self.template)
        d.rounded_rectangle(
            (0, 0, MW + 3, MH + 111), 18, INK, outline=(151, 184, 197), width=2
        )
        d.ellipse((19, 19, 34, 34), fill=HITS)
        text(d, 45, 26, "/scan", 23)
        for i, c in enumerate(self.colours):
            x = 139 + 20 * i
            d.ellipse((x, 19, x + 15, 34), fill=c)
        text(d, 207, 26, "SIM", 23)
        text(d, MW - 105, 26, "1 m", 21, WHITE, "rm")
        x = MW - 21 - SCALE
        d.line(
            ((x, 22), (x, 31), (x + SCALE, 31), (x + SCALE, 22)), fill=WHITE, width=3
        )
        y = MH + 82
        for x, c, label in [
            (20, CYAN, "Plan"),
            (166, GOLD, "Track"),
            (316, TEAL, "Goal"),
        ]:
            if label == "Goal":
                d.ellipse((x + 4, y - 10, x + 24, y + 10), outline=TEAL, width=4)
            else:
                d.line((x, y, x + 31, y), fill=c, width=6)
            text(d, x + 40, y, label, 24, c)
        fade = np.linspace(0, 1, 180)[:, None, None] ** 1.05
        self.multiplier = (1 - 0.96 * fade).astype("float32")
        self.tint = (fade * [4, 12, 18]).astype("float32")

    def mini(self, r):
        b = self.background.copy()
        if not r.arrived:
            path(b, r.plan, CYAN, 6)
        path(b, r.track, GOLD, 5)
        for xy, color in zip(r.actors, self.colours, strict=True):
            person(b, xy, color)
        points = px(r.scan)
        ok = (
            (points[:, 0] >= 0)
            & (points[:, 0] < MW)
            & (points[:, 1] >= 0)
            & (points[:, 1] < MH)
        )
        for p in points[ok]:
            cv2.circle(b, tuple(p), 4, INK, -1, AA)
            cv2.circle(b, tuple(p), 2, HITS, -1, AA)
        goal = tuple(px(r.goal))
        cv2.circle(b, goal, 13, INK, -1, AA)
        cv2.circle(b, goal, 10, TEAL, 3, AA)
        cv2.circle(b, goal, 3, TEAL, -1, AA)
        x, y, a = r.pose
        c, s = np.cos(a), np.sin(a)
        blade = np.array([[19, 0], [-14, 13], [-8, 0], [-14, -13]])
        arrow = np.rint(blade @ np.array([[c, -s], [-s, -c]]) + px([x, y])).astype(
            np.int32
        )
        cv2.polylines(b, [arrow], True, INK, 7, AA)
        cv2.fillPoly(b, [arrow], GOLD, AA)
        image = self.template.copy()
        image.paste(Image.fromarray(b), (2, 53))
        return image

    def paint(self, rgb, r, speed):
        rgb[-180:] = (rgb[-180:] * self.multiplier + self.tint).astype("uint8")
        out = Image.fromarray(rgb)
        mini = self.mini(r)
        out.paste(mini, (26, 24), mini)
        d = ImageDraw.Draw(out)
        d.rounded_rectangle((W - 301, 24, W - 26, 84), 16, fill=INK)
        text(d, W - 277, 54, "MuJoCo", 27)
        text(d, W - 49, 54, f"{speed:g}×", 27, TEAL, "rm")
        label, accent = r.status
        d.line([(40, 787), (40, 868)], fill=accent, width=7)
        text(d, 68, 796, "UNITREE G1    /    NAV2", 26, accent)
        text(d, 65, 847, label, 46)
        left = "MIN. CLEARANCE" if r.arrived else "FORWARD CMD"
        value = f"{r.minimum:.2f} m" if r.arrived else f"{r.cmd[0]:.2f} m/s"
        text(d, W - 496, 793, left, 27, TEAL if r.arrived else accent, "mm")
        text(d, W - 496, 846, value, 53, WHITE, "mm")
        text(
            d,
            W - 45,
            796,
            "EST. GOAL ERROR" if r.arrived else "TO GOAL",
            25,
            TEAL if r.arrived else WHITE,
            "rm",
        )
        text(d, W - 43, 846, f"{r.dist:.2f} m", 50, WHITE, "rm")
        return np.asarray(out)
