"""Offline audit for exported survey and Nav2 logs. Never read by the estimators.

The simulator supplies world positions and xyzw orientations once per scan.
Use only the first IMU origin and heading to express truth in the map frame.
Do not optimize a rotation, translation, scale or time offset against estimates.
"""

import argparse
import json
import math
import zlib
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def read_json(file):
    return json.loads(file.read_text())


def check_series(a, cols, name):
    require(a.ndim == 2 and a.shape[1] == cols and len(a) > 0, f"Bad shape for {name}")
    require(np.isfinite(a).all(), f"Nonfinite {name}")


def match(reference, stamps):
    """Associate scan times one-to-one. The final Livox tick precedes truth by 1 us."""
    stamps = np.asarray(stamps)
    require(
        len(stamps) and np.isfinite(stamps).all(), "Missing or nonfinite timestamps"
    )
    require(
        np.all(np.diff(reference) > 0) and np.all(np.diff(stamps) > 0),
        "Time went backwards",
    )
    right = np.searchsorted(reference, stamps).clip(0, len(reference) - 1)
    left = np.maximum(0, right - 1)
    idx = np.where(
        abs(stamps - reference[left]) < abs(stamps - reference[right]), left, right
    )
    require(
        np.all(np.diff(idx) > 0), "Multiple estimates matched the same ground truth"
    )
    require(
        np.max(abs(stamps - reference[idx])) <= 2e-6, "Unmatched timestamp (limit 2 us)"
    )
    return idx


def truth_data(folder):
    t = np.load(folder / "evaluation_only.npy", allow_pickle=False)
    check_series(t, 11, "ground truth")
    require(np.allclose(np.diff(t[:, 0]), 0.1, atol=1e-7, rtol=0), "Missing scan truth")
    require(
        np.max(abs(np.linalg.norm(t[:, 4:8], axis=1) - 1)) < 1e-6, "Bad IMU quaternion"
    )
    imu = Rotation.from_quat(t[:, 4:8])
    yaw0 = float(imu[0].as_euler("xyz")[2])
    level = Rotation.from_euler("z", -yaw0)
    meta = dict(
        first_time_s=t[0, 0],
        origin_world_m=t[0, 1:4].tolist(),
        initial_yaw_rad=yaw0,
        duration_s=t[-1, 0] - t[0, 0],
        scans=len(t),
    )
    return (
        t[:, 0],
        level.apply(t[:, 1:4] - t[0, 1:4]),
        level * imu,
        level.apply(t[:, 8:11] - t[0, 1:4]),
        meta,
    )


def distance(xyz):
    return float(np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1).sum())


def rmse(a):
    return float(np.sqrt(np.mean(np.square(a))))


def errors(estimated, actual):
    delta = estimated - actual
    check_series(delta, 3, "pose residuals")
    xy = np.linalg.norm(delta[:, :2], axis=1)
    angle = np.rad2deg(np.arctan2(np.sin(delta[:, 2]), np.cos(delta[:, 2])))
    return dict(
        samples=len(xy),
        xy_rmse_m=rmse(xy),
        xy_p95_m=float(np.percentile(xy, 95)),
        xy_max_m=float(xy.max()),
        last_xy_m=float(xy[-1]),
        yaw_rmse_deg=rmse(angle),
        yaw_max_deg=float(abs(angle).max()),
    )


def read_xyz(file):
    with file.open("rb") as stream:
        header = {}
        for line in stream:
            key, _, value = line.decode("ascii").strip().partition(" ")
            header[key] = value
            if key == "DATA":
                break
        require(
            header.get("DATA") == "binary"
            and header.get("FIELDS") == "x y z"
            and header["SIZE"] == "4 4 4"
            and header["TYPE"] == "F F F"
            and header["COUNT"] == "1 1 1",
            f"Expected binary XYZ PCD at {file}",
        )
        n = int(header["POINTS"])
        raw = stream.read()
    require(
        len(raw) == 12 * n and n == int(header["WIDTH"]) * int(header["HEIGHT"]),
        f"PCD size mismatch at {file}",
    )
    xyz = np.frombuffer(raw, dtype="<f4").reshape(n, 3)
    check_series(xyz, 3, str(file))
    return xyz


def verify_export(root, trajectory, report):
    """Rebuild all voxel centroids in one pass from independently decoded keyframes."""
    folder = root / "survey" / "pgo"
    exported = read_xyz(folder / "map_3d_pgo.pcd")
    parts = []
    for i, (x, y, z, yaw, stamp) in enumerate(trajectory):
        frame = folder / "keyframes" / f"{i:08d}"
        meta = read_json(frame / "pose.json")
        xyz = read_xyz(frame / "cloud.pcd")
        require(
            meta["id"] == i
            and meta["stamp_sec"] == stamp
            and meta["z"] == z
            and meta["point_count"] == len(xyz)
            and meta["crc32"] == zlib.crc32(xyz),
            f"Bad keyframe {i}",
        )
        parts.append(Rotation.from_euler("z", yaw).apply(xyz) + [x, y, z])
    pts = np.concatenate(parts)
    keys = np.floor(pts / report["config"]["voxel_size"]).astype(np.int64)
    _, ix, count = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    sums = np.zeros((len(count), 3))
    np.add.at(sums, ix.ravel(), pts)
    reconstructed = sums / count[:, None]
    require(
        len(exported) == len(count) == report["map_points"], "Wrong map point count"
    )
    residual = np.linalg.norm(reconstructed - exported, axis=1)
    require(residual.max() < 2e-6, "Map does not match optimized keyframes")

    grid = read_json(root / "grid.json")
    nav_map = yaml.safe_load((root / "grid" / "map.yaml").read_text())
    require(
        nav_map["image"] == "map.pgm"
        and nav_map["mode"] == "trinary"
        and nav_map["negate"] == 0
        and grid["input_points"] == len(exported)
        and grid["raycast_viewpoints"] == len(trajectory),
        "Wrong Nav2 map metadata",
    )
    for key in ("resolution", "origin", "occupied_thresh", "free_thresh"):
        require(nav_map[key] == grid[key], f"Grid mismatch for {key}")
    with (root / "grid" / nav_map["image"]).open("rb") as pgm:
        require(pgm.readline().strip() == b"P5", "Expected binary PGM")
        w, h = map(int, pgm.readline().split())
        require(pgm.readline().strip() == b"255", "Expected 8-bit pixels")
        pixels = np.frombuffer(pgm.read(), dtype=np.uint8).reshape(h, w)
    occupancy = 1.0 - pixels / 255.0
    free = int(np.sum(occupancy < nav_map["free_thresh"]))
    occupied = int(np.sum(occupancy > nav_map["occupied_thresh"]))
    require(
        (w, h, free, occupied)
        == tuple(grid[k] for k in ("width", "height", "free_cells", "occupied_cells"))
        and free
        and occupied,
        "PGM size or pixel count differs from converter output",
    )
    return dict(
        points=len(exported),
        max_centroid_discrepancy_m=float(residual.max()),
        keyframe_points=len(pts),
        grid_width=w,
        grid_height=h,
        resolution_m=grid["resolution"],
        free_cells=free,
        occupied_cells=occupied,
        unknown_cells=w * h - free - occupied,
        viewpoints=grid["raycast_viewpoints"],
    )


def survey(root):
    folder = root / "survey"
    ts, xyz, imu, pelvis, meta = truth_data(folder)
    summary = read_json(folder / "pgo" / "summary.json")
    report = read_json(folder / "pgo" / "pgo_report.json")
    raw = np.loadtxt(folder / "fastlio.csv", delimiter=",", skiprows=1, ndmin=2)
    pgo = np.loadtxt(
        folder / "pgo" / "trajectory_pgo.csv", delimiter=",", skiprows=1, ndmin=2
    )
    check_series(raw, 8, "FAST-LIO")
    check_series(pgo, 5, "PGO")
    require(
        len(ts) == summary["input_scans"]
        and len(raw) == summary["fastlio_outputs"]
        and len(pgo) == summary["keyframes"] == report["keyframes"],
        "Wrong sample count",
    )
    require(
        summary["loops"] == report["accepted_loops"] > 0
        and report["converged"]
        and summary["dropped_pairs"] == summary["invalid_pairs"] == 0,
        "Missing constraints, unconverged PGO or dropped data",
    )
    i = match(ts, raw[:, 0])
    k = match(raw[:, 0], pgo[:, 4])
    require(
        np.array_equal(i, np.arange(3, len(ts)))
        and np.array_equal(i[k], match(ts, pgo[:, 4])),
        "Incomplete or mismatched timestamps after the three initialization scans",
    )
    rotation = Rotation.from_euler("xyz", summary["level_rpy"])
    raw_xyz = rotation.apply(raw[:, 1:4])
    raw_yaw = (rotation * Rotation.from_quat(raw[:, 4:8])).as_euler("xyz")[:, 2]
    f = np.column_stack([raw_xyz[:, :2], raw_yaw])
    actual = np.column_stack([xyz[:, :2], imu.as_euler("xyz")[:, 2]])
    before = errors(f[k], actual[i[k]])
    after = errors(pgo[:, [0, 1, 3]], actual[i[k]])
    out = dict(
        reference=meta,
        imu_distance_m=distance(xyz),
        pelvis_distance_m=distance(pelvis),
        max_time_difference_us=float(abs(ts[i] - raw[:, 0]).max() * 1e6),
        fastlio=errors(f, actual[i]),
        fastlio_keyframes=before,
        pgo_keyframes=after,
        first_keyframe_s=pgo[0, 4],
        last_keyframe_s=pgo[-1, 4],
        accepted_loops=report["accepted_loops"],
        export=verify_export(root, pgo, report),
    )
    if before["xy_rmse_m"]:
        out["keyframe_xy_rmse_reduction_pct"] = 100 * (
            1 - after["xy_rmse_m"] / before["xy_rmse_m"]
        )
    return out


def navigation(folder):
    ts, xyz, imu, pelvis, meta = truth_data(folder)
    records = [
        json.loads(line) for line in (folder / "track.jsonl").read_text().splitlines()
    ]
    result = read_json(folder / "result.json")
    times = np.array([row["t"] for row in records])
    pose = np.array([row["pose"] for row in records])
    commands = np.array([row["cmd"] for row in records])
    check_series(pose, 3, "navigation pose")
    check_series(commands, 3, "command velocities")
    ix = match(ts, times)
    require(
        np.array_equal(ix, np.arange(3, len(ts)))
        and len(ix) == result["fastlio_outputs"]
        and len(ts) == result["lidar_scans"],
        "Missing navigation frames",
    )

    # These are the nominal Rev 1.0 inverted Mid-360 extrinsics from sensors.py.
    # T_map_center = T_map_imu * T_imu_lidar * inv(T_center_lidar).
    # Do not zero the base xy here. Map (0, 0) is the initial IMU, not the pelvis.
    mapping = yaml.safe_load((folder / "frontend.yaml").read_text())["/**"][
        "ros__parameters"
    ]["mapping"]
    imu_lidar = Rotation.from_matrix(np.array(mapping["extrinsic_R"]).reshape(3, 3))
    center_lidar = Rotation.from_euler("xyz", [math.pi, 0.05112069379091391, 0.0])
    center = imu * imu_lidar * center_lidar.inv()
    base = (
        xyz
        + imu.apply(mapping["extrinsic_T"])
        - center.apply([-0.00368, 0.00003, 0.472434])
    )
    nominal = np.column_stack([base[:, :2], center.as_euler("xyz")[:, 2]])
    base_err = errors(pose, nominal[ix])

    plans = [row["plan"] for row in records if row["plan"] is not None]
    require(
        0 < len(plans) <= result["plans"]
        and result["cmd_vel_messages"] > 0
        and np.any(commands),
        "No route or control messages",
    )
    for p in plans:
        check_series(np.asarray(p), 2, "Nav2 plan")
        require(len(p) >= 2, "Empty navigation segment")
    goals = result["goals"]
    commanded = []
    for row in records:
        active = row["goal"]
        if active is not None and (not commanded or commanded[-1] != active):
            commanded.append(active)
    require(goals and commanded == [g["goal"] for g in goals], "Missing or extra goals")
    goal_rows = match(times, [g["t"] for g in goals])
    reached = []
    for row, goal in zip(goal_rows, goals):
        require(
            goal["status"] == 4
            and records[row]["goal"] == goal["goal"]
            and np.allclose(pose[row], goal["pose"], rtol=0, atol=1e-8),
            "Goal result missing or inconsistent with track",
        )
        x, y, yaw = goal["goal"]
        estimated_error = math.dist(pose[row, :2], [x, y])
        yaw_error = abs(math.remainder(pose[row, 2] - yaw, math.tau))
        require(
            estimated_error <= 0.15 and yaw_error <= 0.24,
            "Mission acceptance limit exceeded",
        )
        j = ix[row]
        reached.append(
            dict(
                time_s=times[row],
                goal=goal["goal"],
                status=goal["status"],
                estimate_xy_m=pose[row, :2].tolist(),
                estimate_error_m=estimated_error,
                estimate_yaw_error_deg=math.degrees(yaw_error),
                pelvis_xy_m=pelvis[j, :2].tolist(),
                pelvis_error_m=math.dist(pelvis[j, :2], [x, y]),
            )
        )
    req_file = folder / "requests.jsonl"
    if req_file.exists():
        # The first request settles the robot. The final request stops it.
        requests = [json.loads(line) for line in req_file.read_text().splitlines()]
        scans = [r for r in requests if r["request"].get("steps") == 20]
        require(
            len(scans) == len(ts) and requests[-1]["request"].get("stop") is True,
            "Missing simulator requests or stop",
        )
        require(
            np.array_equal(
                commands, np.array([r["request"]["cmd"] for r in scans])[ix]
            ),
            "Commands differ between track and simulator",
        )
    icp = {row["icp"][0]: row["icp"] for row in records if row.get("icp")}
    if icp:
        require(
            len(icp) == result["icp_updates"]
            and sum(bool(row[-1]) for row in icp.values())
            == result["icp_accepted"]
            > 0,
            "ICP updates disagree with log",
        )
    return dict(
        reference=meta,
        base=base_err,
        goals=reached,
        plan_frames=len(plans),
        icp_updates=len(icp),
        icp_accepted=sum(bool(row[-1]) for row in icp.values()),
        received_plans=result["plans"],
        cmd_vel_messages=result["cmd_vel_messages"],
        max_abs_cmd=np.max(np.abs(commands), axis=0).tolist(),
        max_time_difference_us=float(np.max(abs(ts[ix] - times)) * 1e6),
        initial_base_xy_m=base[0, :2].tolist(),
        initial_pelvis_xy_m=pelvis[0, :2].tolist(),
        initial_estimate_xy_m=pose[0, :2].tolist(),
        mean_estimate_minus_base_xy_m=(pose[:, :2] - base[ix, :2])
        .mean(axis=0)
        .tolist(),
        initial_imu_to_base_xy_m=float(np.linalg.norm(base[0, :2])),
        max_base_to_pelvis_xy_m=float(
            np.linalg.norm(base[:, :2] - pelvis[:, :2], axis=1).max()
        ),
        peak_pelvis_goal_error_m=max(g["pelvis_error_m"] for g in reached),
        pelvis_distance_m=distance(pelvis),
        last_pelvis_xy_m=pelvis[-1, :2].tolist(),
        last_pelvis_goal_error_m=math.dist(pelvis[-1, :2], goals[-1]["goal"][:2]),
    )


def verify_physics(folder):
    file = folder / "verify_step.json"
    require(
        file.is_file() and file.stat().st_size, "Missing physical replay verification"
    )
    check = read_json(file)
    require(
        check["fallen"] is False and not check["unexpected_contact"],
        "Fall or unexpected contact",
    )
    require(check["network_syscalls"] == 0, "Network activity in the simulation worker")
    for name in ("walk.net", "self_test.net"):
        if (folder / name).exists():
            require((folder / name).stat().st_size == 0, f"Unexpected calls in {name}")
    require(
        check["max_error_time_qpos_qvel"] == [0.0, 0.0, 0.0], "Physical replay mismatch"
    )
    require(
        check["physics_hz"] == 200
        and check["sdk_update_hz"] == 50
        and check["steps"] == 4 * check["frames"] > 0
        and check["rpc_velocity_pairs"] > 0,
        "Bad physics or SDK replay counts",
    )
    return check


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--root",
        type=Path,
        required=True,
        help="Run folder containing survey, grid and nav",
    )
    parser.add_argument("--stage", choices=("survey", "nav", "all"), default="all")
    parser.add_argument(
        "--nav-dir",
        default="nav",
        type=Path,
        help="Navigation directory relative to root",
    )
    parser.add_argument("--out", type=Path, help="Optional JSON output path")
    args = parser.parse_args()
    report = {
        "method": "XY ATE in the first IMU frame leveled to gravity. No trajectory alignment."
    }
    if args.stage in ("all", "survey"):
        report["survey"] = survey(args.root)
    if args.stage in ("all", "nav"):
        folder = args.root / args.nav_dir
        report["nav"] = navigation(folder)
        report["nav"]["verified_replay"] = verify_physics(folder)
    text = json.dumps(report, indent=2, allow_nan=False)
    if args.out:
        args.out.write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
