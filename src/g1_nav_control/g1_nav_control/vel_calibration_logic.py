"""Offline velocity tracking & braking-distance analysis for calibrating G1 Nav2/MPPI params."""

import csv
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence


CSV_FIELDS = (
    "stamp_sec",
    "cmd_vx",
    "cmd_vy",
    "cmd_wz",
    "odom_vx",
    "odom_vy",
    "odom_wz",
    "odom_x",
    "odom_y",
    "odom_yaw",
)


def _median(vals: Sequence[float]) -> Optional[float]:
    if not vals:
        return None
    s = sorted(vals)
    n = len(s)
    mid = n // 2
    return float(s[mid]) if n % 2 == 1 else float(0.5 * (s[mid - 1] + s[mid]))


def _axis_metrics(cmd_vals: Sequence[float], odom_vals: Sequence[float], min_cmd: float = 0.08) -> Dict[str, Optional[float]]:
    ratios: List[float] = []
    sq_errs: List[float] = []
    for c, o in zip(cmd_vals, odom_vals):
        if abs(c) >= min_cmd and math.isfinite(c) and math.isfinite(o):
            ratios.append(o / c)
            sq_errs.append((o - c) ** 2)
    if not ratios:
        return {"samples": 0, "tracking_gain": None, "tracking_rmse": None}
    return {
        "samples": len(ratios),
        "tracking_gain": round(float(_median(ratios)), 4),
        "tracking_rmse": round(float(math.sqrt(sum(sq_errs) / len(sq_errs))), 4),
    }


def _estimate_rise_lag_sec(stamps: Sequence[float], cmd_vx: Sequence[float], odom_vx: Sequence[float]) -> Optional[float]:
    """Estimate 63% step-response lag tau (sec) on the first sustained forward step."""
    n = len(stamps)
    for i in range(1, n):
        if abs(cmd_vx[i - 1]) < 0.02 and cmd_vx[i] >= 0.12:
            target = cmd_vx[i]
            t0 = stamps[i]
            thresh = 0.632 * target
            for j in range(i, n):
                if cmd_vx[j] < 0.5 * target:
                    break
                if odom_vx[j] >= thresh:
                    return round(max(0.0, stamps[j] - t0), 4)
    return None


def _measure_braking_events(
    stamps: Sequence[float],
    cmd_vx: Sequence[float],
    odom_vx: Sequence[float],
    odom_x: Sequence[float],
    odom_y: Sequence[float],
) -> List[Dict[str, float]]:
    """Measure stopping distance, time, and effective deceleration on cmd_vx -> 0 transitions."""
    events: List[Dict[str, float]] = []
    n = len(stamps)
    i = 1
    while i < n:
        if cmd_vx[i - 1] >= 0.10 and abs(cmd_vx[i]) < 0.02 and odom_vx[i] >= 0.08:
            t0 = stamps[i]
            v0 = odom_vx[i]
            x0, y0 = odom_x[i], odom_y[i]
            stopped_idx = None
            for j in range(i + 1, n):
                if abs(cmd_vx[j]) >= 0.05:
                    break
                if abs(odom_vx[j]) <= 0.02:
                    stopped_idx = j
                    break
            if stopped_idx is not None:
                stop_dist = math.hypot(odom_x[stopped_idx] - x0, odom_y[stopped_idx] - y0)
                stop_time = max(1e-3, stamps[stopped_idx] - t0)
                decel = (v0 * v0) / (2.0 * max(stop_dist, 1e-3))
                events.append({
                    "initial_vx_mps": round(v0, 4),
                    "stop_distance_m": round(stop_dist, 4),
                    "stop_time_sec": round(stop_time, 4),
                    "effective_decel_mps2": round(decel, 4),
                })
                i = stopped_idx + 1
                continue
        i += 1
    return events


def analyze_calibration_rows(rows: Sequence[Dict[str, str]], footprint_front_x_m: float = 0.24) -> Dict[str, object]:
    """Analyze recorded /cmd_vel vs /odom rows and recommend calibrated Nav2/MPPI parameters."""
    if len(rows) < 3:
        raise ValueError("Calibration CSV must contain at least 3 rows")

    stamps = [float(r["stamp_sec"]) for r in rows]
    cmd_vx = [float(r["cmd_vx"]) for r in rows]
    cmd_vy = [float(r["cmd_vy"]) for r in rows]
    cmd_wz = [float(r["cmd_wz"]) for r in rows]
    odom_vx = [float(r["odom_vx"]) for r in rows]
    odom_vy = [float(r["odom_vy"]) for r in rows]
    odom_wz = [float(r["odom_wz"]) for r in rows]
    odom_x = [float(r["odom_x"]) for r in rows]
    odom_y = [float(r["odom_y"]) for r in rows]

    braking = _measure_braking_events(stamps, cmd_vx, odom_vx, odom_x, odom_y)
    max_stop_dist = max((e["stop_distance_m"] for e in braking), default=None)
    med_decel = _median([e["effective_decel_mps2"] for e in braking])

    recommendations: Dict[str, object] = {}
    if max_stop_dist is not None:
        # 1.5x safety margin beyond measured stopping distance ahead of front chest edge
        recommendations["collision_monitor_polygon_stop_front_x_m"] = round(
            max(0.45, footprint_front_x_m + 1.5 * max_stop_dist), 3
        )
    if med_decel is not None:
        recommendations["mppi_recommended_ax_min"] = round(-max(0.35, min(1.5, med_decel)), 3)

    return {
        "samples": len(rows),
        "duration_sec": round(stamps[-1] - stamps[0], 3),
        "vx": _axis_metrics(cmd_vx, odom_vx, min_cmd=0.08),
        "vy": _axis_metrics(cmd_vy, odom_vy, min_cmd=0.05),
        "wz": _axis_metrics(cmd_wz, odom_wz, min_cmd=0.10),
        "forward_step_lag_tau_sec": _estimate_rise_lag_sec(stamps, cmd_vx, odom_vx),
        "braking_events": braking,
        "max_stop_distance_m": max_stop_dist,
        "recommended_nav2_params": recommendations,
    }


def analyze_calibration_csv(path: Path, footprint_front_x_m: float = 0.24) -> Dict[str, object]:
    with open(path, newline="", encoding="utf-8") as f:
        return analyze_calibration_rows(list(csv.DictReader(f)), footprint_front_x_m=footprint_front_x_m)
