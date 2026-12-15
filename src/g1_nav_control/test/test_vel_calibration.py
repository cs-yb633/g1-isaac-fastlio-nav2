"""Unit tests for G1 velocity tracking & braking-distance calibration analyzer."""

import csv
import json
import pytest

from g1_nav_control import g1_vel_calibrator
from g1_nav_control.vel_calibration_logic import CSV_FIELDS, analyze_calibration_rows


def test_calibration_analyzer_computes_gain_lag_and_braking_distance(tmp_path, capsys):
    rows = []
    x = 0.0
    dt = 0.05
    # 0..0.5s: stationary; 0.5..2.0s: step cmd_vx=0.30 (gain=0.90, lag~0.20s); 2.0..3.0s: brake to 0
    for k in range(65):
        t = k * dt
        if t < 0.5:
            cmd_vx, odom_vx = 0.0, 0.0
        elif t < 2.0:
            cmd_vx = 0.30
            odom_vx = 0.27 * (1.0 - pow(2.718281828, -(t - 0.5) / 0.20))
        else:
            cmd_vx = 0.0
            odom_vx = max(0.0, 0.27 - 0.60 * (t - 2.0))
        x += odom_vx * dt
        rows.append({
            "stamp_sec": f"{t:.4f}",
            "cmd_vx": f"{cmd_vx:.4f}",
            "cmd_vy": "0.0",
            "cmd_wz": "0.0",
            "odom_vx": f"{odom_vx:.4f}",
            "odom_vy": "0.0",
            "odom_wz": "0.0",
            "odom_x": f"{x:.4f}",
            "odom_y": "0.0",
            "odom_yaw": "0.0",
        })

    report = analyze_calibration_rows(rows)
    assert report["vx"]["tracking_gain"] == pytest.approx(0.90, abs=0.05)
    assert 0.15 <= report["forward_step_lag_tau_sec"] <= 0.35
    assert len(report["braking_events"]) == 1
    assert report["max_stop_distance_m"] > 0.04
    assert report["recommended_nav2_params"]["collision_monitor_polygon_stop_front_x_m"] >= 0.45
    assert report["recommended_nav2_params"]["mppi_recommended_ax_min"] < -0.35

    csv_path = tmp_path / "calib.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        w.writeheader()
        w.writerows(rows)
    rc = g1_vel_calibrator.main(["analyze", "--input", str(csv_path)])
    assert rc == 0
    cli_report = json.loads(capsys.readouterr().out)
    assert cli_report["samples"] == 65
