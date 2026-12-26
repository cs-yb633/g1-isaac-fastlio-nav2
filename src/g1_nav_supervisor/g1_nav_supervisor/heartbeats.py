"""Freshness and sensor validity checks shared by supervision and preflight."""

from dataclasses import dataclass
import math
from typing import Optional


def valid_scan(msg):
    return (msg.header.frame_id == "base_footprint"
            and math.isfinite(msg.angle_increment)
            and len(msg.ranges) * msg.angle_increment >= math.tau - 0.02
            and any(math.isfinite(r) and msg.range_min <= r <= msg.range_max
                    for r in msg.ranges))


def valid_odom(msg):
    return msg.header.frame_id == "odom" and msg.child_frame_id == "base_footprint"


@dataclass
class Heartbeat:
    """Require both source time and receipt time to be fresh."""

    received_ns: Optional[int] = None
    stamp_ns: Optional[int] = None

    def observe(self, now_ns, ros_ns, stamp_ns=None):
        if stamp_ns is not None and not (self.stamp_ns or 0) < stamp_ns <= ros_ns:
            return False
        self.received_ns, self.stamp_ns = now_ns, stamp_ns
        return True

    def age(self, now_ns, ros_ns):
        if self.received_ns is None:
            return None
        if self.stamp_ns is None:
            return now_ns - self.received_ns
        if ros_ns < self.stamp_ns:
            return -1
        return max(now_ns - self.received_ns, ros_ns - self.stamp_ns)
