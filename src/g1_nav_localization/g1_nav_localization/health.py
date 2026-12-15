"""Localization validity in ROS nanoseconds. Replaying a sample cannot extend its lease."""

import math


class LocalizationHealth:
    def __init__(self, scan_timeout, odom_timeout, tracking_timeout):
        values = (scan_timeout, odom_timeout, tracking_timeout)
        if not all(math.isfinite(x) and x > 0 for x in values):
            raise ValueError("Invalid localization timeouts")
        self.scan_limit, self.odom_limit, self.track_limit = [int(x * 1e9) for x in values]
        self.reset()

    def reset(self):
        self.scan = self.success = 0
        self.failed = ""
        self.lost_at = 0

    def fresh_scan(self, now, stamp):
        return stamp > 0 and 0 <= now - stamp <= self.scan_limit

    def status(self, now, odom):
        valid = odom > 0 and 0 <= now - odom <= self.odom_limit
        reason = self.failed
        if not self.scan:
            state = "UNINITIALIZED"
        elif reason in ("missing_odom_base_tf", "odom_jump"):
            state, valid = "LOST", False
        elif not valid:
            state, reason = "LOST", "missing_or_stale_odom"
        elif not self.fresh_scan(now, self.scan):
            state, reason = "LOST", "stale_scan"
        elif self.lost_at and self.success <= self.lost_at:
            state, reason = "LOST", "awaiting_new_alignment"
        elif not self.success:
            state = "LOCALIZING"
        elif not 0 <= now - self.success <= self.track_limit:
            state, reason = "LOST", "icp_timeout"
        else:
            state = "DEGRADED" if reason else "TRACKING"
        if state == "LOST":
            self.lost_at = self.success
        return dict(state=state, localized=state in ("TRACKING", "DEGRADED"),
                    stamp_ns=now, tf_valid=valid, reject_reason=reason)
