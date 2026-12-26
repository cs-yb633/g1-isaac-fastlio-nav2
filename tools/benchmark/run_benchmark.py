#!/usr/bin/env python3
"""Run all five G1 navigation regressions and return nonzero on any failure."""

import argparse
import csv
import os
from pathlib import Path
import sys
import time
import traceback

import yaml

# Small ICP systems should not create a BLAS thread pool per fit.
os.environ["OPENBLAS_NUM_THREADS"] = "1"
if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    __package__ = "tools.benchmark"

from . import metrics  # noqa: E402 (support direct script invocation)
from .replay import offline  # noqa: E402
from .scenarios import NAMES, make_scenario  # noqa: E402

THRESHOLDS = Path(__file__).with_name("thresholds.yaml")


def score(scenario, trace, nominal_labels):
    frames = scenario.frames
    ids = sorted(trace.estimates)
    result = metrics.trajectory_metrics(
        [frames[i].t for i in ids], [frames[i].truth for i in ids], [trace.estimates[i] for i in ids])
    clouds = {i for i, f in enumerate(frames) if f.cloud is not None}
    scans = {i for i, f in enumerate(frames) if f.scan is not None}
    start = int(scenario.name == "sensor_fault_burst")
    valid = set(range(start, len(frames)))
    qualified = set(range(start + 4, len(frames)))
    result.update({
        "input_frames": len(frames), "accepted_fits": len(ids),
        "fit_coverage": len(clouds.intersection(ids)) / len(clouds),
        "cloud_coverage": len(clouds & trace.clouds) / len(clouds),
        "scan_coverage": len(scans & trace.scans) / len(scans),
        "fastlio_coverage": len(valid.intersection(trace.odom)) / len(valid),
        "dog_odom_coverage": len(qualified & trace.dog) / len(qualified),
    })
    expected = [f.cmd for f in frames if f.cmd is not None]
    if expected:
        if [tuple(v) for _, v, _ in trace.commands] != expected:
            raise ValueError("DDS command sequence differs from scenario")
        result["command_coverage"] = len(trace.commands) / len(expected)

    if scenario.name == "nominal_multiroom":
        result["false_degenerate_rate"] = sum(trace.degenerate.values()) / len(ids)
    elif scenario.name == "degenerate_corridor":
        if not nominal_labels:
            raise ValueError("Need multiroom negatives for degeneracy precision")
        # Include normal-room negatives. An always-positive detector must fail.
        result.update(metrics.detection_metrics(
            [False] * len(nominal_labels) + [True] * len(ids),
            nominal_labels + [trace.degenerate[i] for i in ids]))
        result["max_longitudinal_correction_m"] = max(
            abs(trace.estimates[i][0] - trace.odom[i][0]) for i in ids)
    elif scenario.initial_pose is not None:
        result.update(metrics.relocalization_metrics([
            [(i + 1, frames[i].truth, trace.estimates[i]) for i in ids]
        ]))
    elif scenario.name == "sensor_fault_burst":
        result.update(metrics.fault_metrics(trace))
    elif scenario.name == "omni_vel_and_estop":
        result.update(metrics.omni_metrics(trace))
    return result


def verdict(name, values, config):
    if not config.get(name) or not config.get("common"):
        return [f"Missing threshold group for {name} or common"]
    failures = metrics.check_thresholds(values, {**config["common"], **config[name]})
    # No user calibration may waive the safety invariant.
    if name in ("sensor_fault_burst", "omni_vel_and_estop"):
        if values.get("unsafe_releases") != 0 or values.get("interlock_block_rate") != 1:
            failures.append("Every blocked motion attempt must leave the output at zero")
    return failures


def save_pairs(path, scenario, trace):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["t_s", "x", "y", "yaw", "estimate_x", "estimate_y", "estimate_yaw", "degenerate"])
        for i, frame in enumerate(scenario.frames):
            writer.writerow([frame.t, *frame.truth, *trace.estimates.get(i, ("", "", "")),
                             trace.degenerate.get(i, "")])


def run(mode, seed, out_dir, thresholds):
    start = time.monotonic()
    replay = offline
    if mode == "ros2_live":
        os.environ.setdefault("ROS_DOMAIN_ID", "84")
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        from .ros2_live import live
        replay = live
    config = yaml.safe_load(thresholds.read_text(encoding="utf-8"))
    records = {}
    nominal_labels = []
    out_dir.mkdir(parents=True, exist_ok=True)
    for name in NAMES:
        values = {}
        try:
            scenario = make_scenario(name, seed)
            pcd = out_dir / f"{name}.pcd"
            scenario.save(pcd)
            trace = replay(scenario, pcd)
            save_pairs(out_dir / f"{name}.csv", scenario, trace)
            values = score(scenario, trace, nominal_labels)
            if name == "nominal_multiroom":
                nominal_labels = list(trace.degenerate.values())
            failures = verdict(name, values, config)
        except Exception as error:
            traceback.print_exc()
            failures = [f"{type(error).__name__} {error}"]
        records[name] = {"metrics": values, "failures": failures, "passed": not failures}
        print("FAIL" if failures else "PASS", name, *failures, flush=True)

    passed = all(record["passed"] for record in records.values())
    report = dict(mode=mode, seed=seed, passed=passed, duration_s=time.monotonic() - start,
                  scenarios=records)
    metrics.write_report(out_dir, report, config)
    print(f"{mode} {'PASS' if passed else 'FAIL'} in {report['duration_s']:.3f} s. Reports in {out_dir}")
    return 0 if passed else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("offline", "ros2_live"), default="offline")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--thresholds", type=Path, default=THRESHOLDS)
    parser.add_argument("--out-dir", type=Path, default=Path("log/benchmark"))
    return run(**vars(parser.parse_args()))


if __name__ == "__main__":
    sys.exit(main())
