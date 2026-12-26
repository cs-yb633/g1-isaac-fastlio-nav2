"""Associate a past Nav2 message with each rendered state and show routes in map coordinates."""

import json
import math

import cart
import numpy as np
from path_geometry import box_distance

CYAN = (55, 211, 255)
GOLD = (255, 193, 44)
WHITE = (246, 251, 255)
TEAL = (83, 246, 189)
ORANGE = (255, 117, 32)
INK = (8, 22, 35)


def dashed(xy, period=0.21):
    # Place dashes at equal distances even when adjacent plan points are irregular.
    ds = np.r_[0.0, np.linalg.norm(np.diff(xy, axis=0), axis=1).cumsum()]

    def where(v):
        return [np.interp(v, ds, xy[:, i]) for i in (0, 1)]

    return [
        np.array([where(d), where(min(d + 0.58 * period, ds[-1]))])
        for d in np.arange(0, ds[-1], period)
    ]


def intersects(path, center, half):
    return box_distance(path, center, half)[1] == 0


class Routes:
    def __init__(self, root, world, report):
        self.world = world
        folder = root / "nav"

        def read(name):
            return json.loads((folder / name).read_text())

        cfg = read("cart.json")
        self.trigger = cfg["trigger"]
        self.parked = cfg["parked_at"]
        self.start = np.array(cfg["start"])[:2]
        self.half = np.array(cfg["half"])[:2]
        self.end = np.array(cfg["end"])[:2]
        np.testing.assert_allclose(
            cart.position(self.parked + 1, self.trigger)[:2], self.end
        )
        result = read("result.json")
        (finished,) = result["goals"]
        if finished["status"] != 4:
            raise ValueError("Nav2 did not report a successful action")
        self.arrival = finished["t"]
        self.goal = np.array(finished["goal"][:2])
        self.final_error = finished["error_m"]
        check = json.loads((report or (root / "avoidance.json")).read_text())
        clearance = check["clearance"]
        self.clearance = clearance["minimum_clearance_m"]
        if not (
            0 < self.clearance
            and self.trigger < clearance["closest_time_s"] < self.arrival
        ):
            raise ValueError("No verified pass before reaching the goal")
        rows = [
            json.loads(line)
            for line in (folder / "track.jsonl").read_text().splitlines()
        ]
        self.t = np.array([row["t"] for row in rows])
        if not np.all(np.diff(self.t) > 0):
            raise ValueError("Unordered scan times")
        self.poses = np.array([row["pose"] for row in rows])
        self.scans = []
        self.plans = []
        latest = None
        self.updates = []
        for i, row in enumerate(rows):
            scan = np.array(row["scan_xy"], float).reshape(-1, 2)
            if not np.all(np.isfinite(scan)):
                raise ValueError("Non-finite scan point")
            x, y, a = self.poses[i]
            s, c = math.sin(a), math.cos(a)
            self.scans.append(scan @ np.array([[c, s], [-s, c]]) + [x, y])
            if row["plan"] is not None:
                latest = np.array(row["plan"])[:, :2]
                self.updates.append(i)
            self.plans.append(latest)
        self.first = self.updates[0]
        self.original = self.plans[self.first]
        self.lab_original = world.to_lab(self.original)
        self.dashes = dashed(self.original)
        self.begin = self.t[self.first]
        if not intersects(self.lab_original, self.end, self.half):
            raise ValueError("The original route does not intersect the parked cart")
        self.goal_ring = np.c_[
            np.cos(np.linspace(0, 2 * np.pi, 37)), np.sin(np.linspace(0, 2 * np.pi, 37))
        ]
        self.change = check["plans"]["first_clear_plan_s"]
        if not (
            check["passed"]
            and check["event"]["trigger"] == self.trigger
            and check["goal"]["time_s"] == self.arrival
            and check["goal"]["estimate_error_m"] == self.final_error
            and check["plans"]["original_plan_s"] == self.begin
            and self.change in self.t[self.updates]
        ):
            raise ValueError("Audit and recording do not match")

    def at(self, t):
        j = np.searchsorted(self.t, t + 1e-8, side="right") - 1
        if j < self.first:
            raise ValueError("Select a time after the first Nav2 plan")
        self.j = j
        self.pose = self.poses[j]
        self.track = self.poses[self.first : j + 1, :2]
        self.hits = self.scans[j]
        self.plan = self.plans[j]
        self.center = np.array(cart.position(t, self.trigger))[:2]
        self.box = self.world.to_map(
            self.center + np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * self.half
        )
        self.arrived = t >= self.arrival
        self.blocked = intersects(self.lab_original, self.center, self.half)
        self.show_original = self.blocked or t >= self.change
        self.dist = np.linalg.norm(self.pose[:2] - self.goal)
        if self.arrived:
            self.status, self.accent = "Goal reached", TEAL
        elif self.world.to_lab(self.pose[:2])[0] > self.center[0] + self.half[0]:
            self.status, self.accent = "Past the cart", TEAL
        elif t >= self.change:
            passing = np.linalg.norm(self.pose[:2] - self.original[0]) > 1.15
            self.status, self.accent = (
                ("Passing the cart" if passing else "Route replanned"),
                CYAN,
            )
        elif self.blocked:
            self.status, self.accent = "Route blocked", ORANGE
        elif np.linalg.norm(self.center - self.start) > 0.002:
            self.status, self.accent = "Cart entering", ORANGE
        else:
            self.status, self.accent = "Initial route", CYAN

    def floor(self, view):
        # Geometries exist only in the visualizer. They never enter mj_step or the sensors.
        if self.show_original:
            for segment in self.dashes:
                view.path(segment, (218, 226, 231), 0.036, 0.003)
        if not self.arrived:
            view.path(self.plan, (8, 155, 255), 0.057, 0.006)
        view.path(self.track, (255, 169, 8), 0.052, 0.009)
        view.path(self.goal + self.goal_ring * 0.19, (15, 232, 146), 0.045, 0.012)
