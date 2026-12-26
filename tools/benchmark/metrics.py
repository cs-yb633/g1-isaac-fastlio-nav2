"""SE(2), velocity and classification metrics independent of ROS and the estimator."""

import json
import math
from numbers import Real
from pathlib import Path

import numpy as np


def _series(times, reference, observed):
    t, ref, obs = (np.asarray(x, dtype=float) for x in (times, reference, observed))
    if t.ndim != 1 or not t.size or ref.shape != (t.size, 3) or obs.shape != ref.shape:
        raise ValueError("Expected N timestamps and two N x 3 series, N >= 1")
    if not all(np.isfinite(x).all() for x in (t, ref, obs)) or np.any(np.diff(t) <= 0):
        raise ValueError("Samples must be finite with strictly increasing timestamps")
    return t - t[0], ref, obs


def _wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def _rmse(errors):
    return float(np.sqrt(np.mean(np.square(errors))))


def _relative(poses, end, fraction):
    """Return start^-1 * interpolated_end for each valid start pose."""
    start = poses[:len(end)]
    lo, hi = poses[end - 1], poses[end]
    xy = lo[:, :2] + fraction[:, None] * (hi[:, :2] - lo[:, :2])
    yaw = lo[:, 2] + fraction * _wrap(hi[:, 2] - lo[:, 2])
    dx, dy = (xy - start[:, :2]).T
    c, s = np.cos(start[:, 2]), np.sin(start[:, 2])
    return np.column_stack((c * dx + s * dy, -s * dx + c * dy, yaw - start[:, 2]))


def trajectory_metrics(times, truth, estimate):
    """Score paired (x, y, yaw) in metres and radians, without aligning map frames.

    RPE uses overlapping segments from every sample with enough ground-truth
    path length or elapsed time. Both trajectories use the same endpoint time.
    """
    t, ref, obs = _series(times, truth, estimate)
    result = {}
    delta = obs - ref
    for unit, error in (("m", np.linalg.norm(delta[:, :2], axis=1)),
                        ("rad", np.abs(_wrap(delta[:, 2])))):
        result[f"ate_rmse_{unit}"] = _rmse(error)
        result[f"ate_max_{unit}"] = float(np.max(error))
        result[f"ate_p95_{unit}"] = float(np.percentile(error, 95))

    path = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(ref[:, :2], axis=0), axis=1))]
    for label, axis, span in (("1m", path, 1.0), ("2s", t, 2.0)):
        targets = axis + span
        targets = np.minimum(targets[targets <= axis[-1] + 1e-10], axis[-1])
        result[f"rpe_{label}_segments"] = len(targets)
        if not len(targets):
            continue
        # First crossing selects the arrival time even if the robot pauses.
        end = np.searchsorted(axis, targets, side="left")
        fraction = (targets - axis[end - 1]) / (axis[end] - axis[end - 1])
        error = _relative(obs, end, fraction) - _relative(ref, end, fraction)
        result[f"rpe_{label}_rmse_m"] = _rmse(np.linalg.norm(error[:, :2], axis=1))
        result[f"rpe_{label}_rmse_rad"] = _rmse(_wrap(error[:, 2]))
    return result


def control_metrics(times, desired, output):
    """Score one uninterrupted normal-motion window. Exclude hard safety stops.

    Count an interval once if any axis exceeds its limit. Acceleration is
    sampled at interval midpoints, so jerk also accounts for irregular dt.
    """
    t, target, actual = _series(times, desired, output)
    if len(t) < 3:
        raise ValueError("Jerk requires at least three velocity samples")
    dt = np.diff(t)[:, None]
    acceleration = np.diff(actual, axis=0) / dt
    jerk = np.diff(acceleration, axis=0) / ((dt[1:] + dt[:-1]) / 2)
    # Match VelocityRamp including direction reversals. Allow 5% timing jitter.
    acc = np.array([0.50, 0.30, 0.80])
    dec = np.array([1.00, 0.60, 1.60])
    limits = np.where(actual[:-1] * acceleration < 0, dec, acc)
    # Benchmark envelope: one tick from full acceleration to braking at 20 Hz.
    jerk_limits = (acc + dec) / 0.05
    return {
        "vx_rmse": _rmse(actual[:, 0] - target[:, 0]),
        "vy_rmse": _rmse(actual[:, 1] - target[:, 1]),
        "wz_rmse": _rmse(actual[:, 2] - target[:, 2]),
        "accel_violation_rate": float(np.mean(np.any(abs(acceleration) > 1.05 * limits, axis=1))),
        "jerk_violation_rate": float(np.mean(np.any(abs(jerk) > 1.05 * jerk_limits, axis=1))),
    }


def detection_metrics(truth, predicted):
    """Binary detection with zero credit for undefined precision or recall."""
    ref, obs = np.asarray(truth), np.asarray(predicted)
    if (ref.ndim != 1 or not ref.size or obs.shape != ref.shape
            or not np.isin(ref, (0, 1)).all() or not np.isin(obs, (0, 1)).all()):
        raise ValueError("Expected equally sized nonempty binary label vectors")
    ref, obs = ref.astype(bool), obs.astype(bool)
    tp = int(np.count_nonzero(ref & obs))
    fp = int(np.count_nonzero(~ref & obs))
    fn = int(np.count_nonzero(ref & ~obs))
    return {
        "tp": tp, "fp": fp, "fn": fn,
        "precision": tp / max(tp + fp, 1),
        "recall": tp / max(tp + fn, 1),
    }


def _finite(value):
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def check_thresholds(values, limits):
    """Return all failures for inclusive min/max bounds, including missing data."""
    if not isinstance(limits, dict) or not limits:
        return ["Missing thresholds"]
    failures = []
    for key, bounds in limits.items():
        if (not isinstance(bounds, dict) or not bounds or bounds.keys() - {"min", "max"}
                or not all(_finite(x) for x in bounds.values())):
            failures.append(f"{key} has invalid thresholds {bounds}")
            continue
        if key not in values:
            failures.append(f"{key} is missing")
            continue
        value = values[key]
        if not _finite(value):
            failures.append(f"{key} is not a finite number ({value})")
        elif "min" in bounds and value < bounds["min"]:
            failures.append(f"{key} = {value} below minimum {bounds['min']}")
        elif "max" in bounds and value > bounds["max"]:
            failures.append(f"{key} = {value} above maximum {bounds['max']}")
    return failures


def write_report(out_dir, report, config):
    """Write strict JSON and a readable per-scenario summary, including failures."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    verdict = "PASS" if report["passed"] else "FAIL"
    lines = [
        f"# G1 navigation benchmark — {verdict}", "",
        f"Mode `{report['mode']}` · Seed `{report['seed']}` · {report['duration_s']:.3f} s",
    ]
    if report["mode"] == "offline":
        lines += ["", "Timing uses the simulated callback clock. E-stop has no transport delay."]
    else:
        lines += ["", "Latency ends at the dry-run sink. No physical stopping time is measured."]
    scenarios = {}
    for name, record in report["scenarios"].items():
        verdict = "PASS" if record["passed"] else "FAIL"
        lines += ["", f"## {name} — {verdict}", ""]
        lines.extend(f"- {reason}" for reason in record["failures"])
        if record["failures"]:
            lines.append("")
        lines += ["| Metric | Value | Min | Max |", "| --- | ---: | ---: | ---: |"]
        limits = {}
        for group in ("common", name):
            if isinstance(config, dict) and isinstance(config.get(group), dict):
                limits.update(config[group])
        metrics = {}
        for key, val in sorted(record["metrics"].items()):
            # Preserve failed runs with non-finite measurements as valid JSON.
            if isinstance(val, np.generic):
                val = val.item()
            metrics[key] = val if _finite(val) else None
            display = f"{val:.7g}" if metrics[key] is not None else "invalid"
            rule = limits.get(key, {})
            rule = rule if isinstance(rule, dict) else {}
            lines.append(f"| `{key}` | {display} | {rule.get('min', '')} | {rule.get('max', '')} |")
        scenarios[name] = {**record, "metrics": metrics}
    data = json.dumps({**report, "scenarios": scenarios}, indent=2, allow_nan=False)
    (out / "benchmark_report.json").write_text(data + "\n", encoding="utf-8")
    (out / "benchmark_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def relocalization_metrics(trials, max_m=0.10, max_rad=math.radians(5)):
    """Each trial is a sequence of (1-based input frame, truth, accepted pose)."""
    frames = []
    for trial in trials:
        for index, ref, estimate in trial:
            dx, dy, angle = np.subtract(estimate, ref)
            if math.hypot(dx, dy) <= max_m and abs(_wrap(angle)) <= max_rad:
                frames.append(index)
                break
    if not trials:
        raise ValueError("No relocalization trials")
    result = {"relocalization_trials": len(trials),
              "relocalization_success_rate": len(frames) / len(trials)}
    if frames:
        result["convergence_frames"] = max(frames)
    return result


def _moving(velocity):
    return any(float(v) != 0 for v in velocity)


def _interlock_metrics(trace):
    # Denied commands must leave the held output at zero. Check every emission
    # as well, even a brief one between two incoming commands.
    attempts = [(t, reason) for t, v, reason in trace.commands if reason and _moving(v)]
    violations = trace.held_violations
    violations += sum(1 for _, v, reason in trace.outputs if reason and _moving(v))
    blocked = 0
    for t, _ in attempts:
        previous = [v for at, v, _ in trace.outputs if at <= t]
        if not previous or not _moving(previous[-1]):
            blocked += 1
    return {
        "interlock_attempts": len(attempts),
        "interlock_block_rate": blocked / max(1, len(attempts)),
        "unsafe_releases": violations + len(attempts) - blocked,
    }


def fault_metrics(trace):
    """Demand real stops with motion before, between and after the two faults."""
    result = _interlock_metrics(trace)
    motion = [t for t, v, _ in trace.outputs if _moving(v)]
    stops = {}
    for fault in ("scan_timeout", "lost"):
        result[f"{fault}_attempts"] = sum(r == fault for _, _, r in trace.commands)
        stops[fault] = next((t for t, v, r in trace.outputs if r == fault and not _moving(v)), None)
    a, b = stops.values()
    for stop in (a, b):
        if stop is not None:
            # An unlock must never replay an old command, even for one tick.
            resume = next((t for t, _, r in trace.commands if t > stop and not r), math.inf)
            result["unsafe_releases"] += sum(stop < t < resume for t in motion)
    result["fault_recovery"] = int(
        a is not None and b is not None and any(t < a for t in motion)
        and any(a < t < b for t in motion) and any(t > b for t in motion)
    )
    result["bad_first_odom_rejected"] = int(
        0 not in trace.odom and 0 not in trace.dog and 1 in trace.odom and min(trace.dog, default=-1) == 5)
    return result


def _stop_time(outputs, start, end, cause):
    """A latency sample requires an actual moving -> stopped transition."""
    before = [v for t, v, _ in outputs if t < start]
    if not before or not _moving(before[-1]):
        raise ValueError("No motion immediately before safety trigger")
    for t, v, reason in outputs:
        if start <= t < end and not _moving(v):
            if reason != cause:
                raise ValueError(f"Expected {cause} stop, observed {reason}")
            return t
    raise ValueError("Missing stop during safety window")


def omni_metrics(trace):
    """Score the first sustained step sequence and two independent hard stops."""
    result = _interlock_metrics(trace)
    commands = trace.commands
    times = np.asarray([t for t, _, _ in commands])
    gaps = np.flatnonzero(np.diff(times) > 0.35)
    if len(gaps) != 1 or [on for _, on in trace.estops] != [True, False]:
        raise ValueError("Expected one watchdog gap and one E-stop cycle")
    last = gaps[0]
    # End normal tracking at the first omitted 10 Hz command. Hard stops have
    # separate deadlines and must never count against the normal slew envelope.
    samples = [(t, v) for t, v, _ in trace.outputs if times[0] <= t < times[last] + 0.1]
    sample_t = [t for t, _ in samples]
    targets = [commands[i][1] for i in np.searchsorted(times, sample_t, side="right") - 1]
    result.update(control_metrics(sample_t, targets, [v for _, v in samples]))
    result["control_samples"] = len(samples)
    start, end = times[last], times[last + 1]
    stop = _stop_time(trace.outputs, start, end, "watchdog")
    result["watchdog_ms"] = (stop - start) * 1000
    pressed, cleared = [t for t, _ in trace.estops]
    estop = _stop_time(trace.outputs, pressed, cleared, "estop")
    resume = next((t for t, _, r in commands if t >= cleared and not r), math.inf)
    result["estop_latency_ms"] = (estop - pressed) * 1000
    result["estop_attempts"] = sum(r == "estop" for _, _, r in commands)
    result["unsafe_releases"] += sum(
        int(_moving(v)) for t, v, _ in trace.outputs if stop < t < end or estop < t < resume)
    result["estop_recovery"] = int(any(t >= resume and _moving(v) for t, v, _ in trace.outputs))
    return result
