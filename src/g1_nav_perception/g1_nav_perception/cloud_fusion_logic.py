"""Approximate-time obstacle fusion. All times are ROS clock nanoseconds."""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class FusionConfig:
    mid360_timeout_sec: float = 0.5
    d435_timeout_sec: float = 0.5
    sync_slop_sec: float = 0.08
    voxel_size: float = 0.04

    def __post_init__(self):
        for value in (self.mid360_timeout_sec, self.d435_timeout_sec):
            if not math.isfinite(value) or value < 1e-9:
                raise ValueError("Sensor timeout must be at least 1 ns")
        if not math.isfinite(self.sync_slop_sec) or self.sync_slop_sec < 0:
            raise ValueError("Invalid synchronization tolerance")
        if not math.isfinite(self.voxel_size) or self.voxel_size <= 0:
            raise ValueError("Invalid voxel size")


@dataclass(frozen=True)
class _Sample:
    stamp_ns: int
    release_ns: int
    points: np.ndarray


class CloudFusion:
    """Anchor on Mid-360 when healthy and use each observation at most once."""

    def __init__(self, config=FusionConfig()):
        self._timeouts = {
            "mid360": int(config.mid360_timeout_sec * 1e9),
            "d435": int(config.d435_timeout_sec * 1e9),
            "ground": int(config.d435_timeout_sec * 1e9),
        }
        self._slop = int(config.sync_slop_sec * 1e9)
        self._voxel = config.voxel_size
        self._queues = {sensor: deque(maxlen=32) for sensor in self._timeouts}
        self._now = self._last_output = self._used_depth = 0
        self._paired = False

    def _advance(self, now_ns):
        if now_ns < self._now:  # New simulation epoch. Never mix observations across it.
            for queue in self._queues.values():
                queue.clear()
            self._last_output = self._used_depth = 0
            self._paired = False
        self._now = now_ns
        for sensor, queue in self._queues.items():
            while queue and now_ns - queue[0].stamp_ns > self._timeouts[sensor]:
                queue.popleft()

    def add(self, sensor: str, stamp_ns: int, points: np.ndarray, now_ns: int) -> bool:
        """Only a fresh, strictly newer measurement can refresh a watchdog."""
        self._advance(now_ns)
        queue = self._queues[sensor]
        timeout = self._timeouts[sensor]
        if stamp_ns <= 0 or not 0 <= now_ns - stamp_ns <= timeout:
            return False
        if queue and stamp_ns <= queue[-1].stamp_ns:
            return False
        points = np.asarray(points, dtype=np.float32)
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            return False
        # Leave a bounded arrival window for the other sensor, even on startup.
        # Delayed samples already past half their lease are eligible immediately.
        release = min(now_ns + self._slop, stamp_ns + timeout // 2)
        queue.append(_Sample(stamp_ns, release, points))
        return True

    def _nearest_depth(self, stamp_ns):
        candidates = (
            d for d in self._queues["d435"]
            if d.stamp_ns > self._used_depth and abs(d.stamp_ns - stamp_ns) <= self._slop
        )
        return min(candidates, key=lambda d: abs(d.stamp_ns - stamp_ns), default=None)

    def _next_cloud(self, expect_ground):
        mid, depth = self._queues["mid360"], self._queues["d435"]
        # Search newest-first, retaining older ready samples so that a continuous
        # stream faster than the wait window cannot starve single-sensor output.
        for anchor in reversed(mid or depth):
            if anchor.stamp_ns <= self._last_output:
                break
            if not mid and anchor.stamp_ns <= self._used_depth:
                break
            match = self._nearest_depth(anchor.stamp_ns) if mid else None
            ground = None
            if match is not None:
                ground = next((g for g in reversed(self._queues["ground"])
                               if g.stamp_ns == match.stamp_ns), None)
            # DDS may deliver depth and its ground support in either order.
            waiting = match is None or (expect_ground and ground is None)
            if waiting and self._now < anchor.release_ns:
                continue
            self._last_output = anchor.stamp_ns
            self._paired = match is not None
            points = anchor.points
            if match is not None:
                # The upstream fixed z cutoff can leak uphill floor. Suppress
                # only lidar returns coincident with observed depth inliers.
                if ground is not None and len(ground.points):
                    tree = cKDTree(ground.points)
                    distance, _ = tree.query(points, distance_upper_bound=0.035)
                    points = points[~np.isfinite(distance)]
                points = np.concatenate((points, match.points))
                self._used_depth = match.stamp_ns
            elif not mid:
                self._used_depth = anchor.stamp_ns
            keys = np.floor(points.astype(np.float64) / self._voxel)
            _, keep = np.unique(keys, axis=0, return_index=True)
            return anchor.stamp_ns, points[keep]
        return None

    def poll(self, now_ns: int, *, expect_ground=False):
        """Return watchdog status and optionally a new (stamp_ns, xyz) observation."""
        self._advance(now_ns)
        cloud = self._next_cloud(expect_ground)
        mid = bool(self._queues["mid360"])
        depth = bool(self._queues["d435"])
        if not mid:
            mode = "degraded_d435_only" if depth else "fault"
        elif (self._paired and now_ns - self._last_output <= self._timeouts["mid360"]
              and now_ns - self._used_depth <= self._timeouts["d435"]):
            mode = "fused"
        else:
            mode = "mid360_only"
        status = dict(stamp_ns=now_ns, mid360_healthy=mid, d435_healthy=depth, mode=mode)
        return status, cloud
