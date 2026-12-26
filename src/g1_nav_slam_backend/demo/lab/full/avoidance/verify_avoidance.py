"""Audit a recorded Nav2 detour without supplying simulator state to navigation.

Use the same MuJoCo version as the physics worker. Distances are sampled at
every 5 ms physics state, including both endpoints, with the cart at that time.
"""

import argparse
import copy
import json
import math
import sys
from pathlib import Path

import cart
import mujoco as mj
import numpy as np
from path_geometry import box_distance, point_to_path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluate import navigation, read_json, require, truth_data, verify_physics


def map_transform(reference):
    # The original survey defines the map axes. Never fit the logged plans to
    # the executed trajectory, even when doing so would reduce the residuals.
    yaw = reference["initial_yaw_rad"]
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(reference["origin_world_m"][:2]), np.array([[c, -s], [s, c]])


def audit_paths(folder, reference, event, timeline):
    records = [
        json.loads(line) for line in (folder / "track.jsonl").read_text().splitlines()
    ]
    origin, rotation = map_transform(reference)
    plans = [
        (row["t"], np.asarray(row["plan"]) @ rotation.T + origin)
        for row in records
        if row["plan"] is not None
    ]
    require(len(plans) >= 2, "At least two recorded global plans are required")
    first_t, first = plans[0]
    parked = np.array(event["end"][:2])
    half = np.array(event["half"])
    require(first_t <= event["moving_at"], "No plan before the cart began moving")
    overlap, _ = box_distance(first, parked, half)
    initial_gap = box_distance(first, np.array(event["start"][:2]), half)[1]
    require(
        overlap > 0 and initial_gap > 0,
        "Initial plan does not cross the new obstruction",
    )

    tangent = first[-1] - first[0]
    require(np.linalg.norm(tangent) > 0, "Degenerate initial plan")
    tangent /= np.linalg.norm(tangent)
    normal = np.array([-tangent[1], tangent[0]])
    extent = half @ abs(tangent)
    time, pelvis = timeline["time_s"], timeline["pelvis_world_xyz_m"][:, :2]
    along = (pelvis - parked) @ tangent
    require(
        along[0] < -extent and along[-1] > extent, "Robot did not travel past the cart"
    )
    crossing = int(np.flatnonzero(along >= 0)[0])
    pass_side = "left" if (pelvis[crossing] - parked) @ normal > 0 else "right"

    # Reject paths beginning beyond the cart. They cannot prove a detour.
    # Distinguish early side changes from the final uninterrupted run of
    # post-parking plans that agree with the actual passing side.
    spanning = []
    committed = []
    for t, path in plans[1:]:
        if not event["moving_at"] < t < time[crossing]:
            continue
        projection = (path - parked) @ tangent
        if projection[0] >= -extent or projection[-1] <= extent:
            continue
        _, gap = box_distance(path, parked, half)
        j = int(np.flatnonzero(projection >= 0)[0])
        alpha = -projection[j - 1] / (projection[j] - projection[j - 1])
        center = path[j - 1] + alpha * (path[j] - path[j - 1])
        side = "left" if (center - parked) @ normal > 0 else "right"
        spanning.append(
            dict(time_s=t, side=side if gap else "blocked", centerline_gap_m=gap)
        )
        if t >= event["parked_at"] and gap > 0 and side == pass_side:
            committed.append(spanning[-1])
        else:
            committed.clear()
    require(committed, "No post-parking plan around the cart on the executed side")
    detours = [p for p in spanning if p["centerline_gap_m"] > 0]
    active = (time >= first_t) & (time <= records[-1]["t"])
    deviations = point_to_path(pelvis[active], first)
    across = (pelvis - first[0]) @ normal
    _, actual_gap = box_distance(pelvis[active], parked, half)
    require(actual_gap > 0, "Pelvis path crosses the parked-cart footprint")
    return dict(
        plans_recorded=len(plans),
        original_plan_s=first_t,
        original_path_length_inside_parked_cart_m=overlap,
        original_path_to_initial_cart_m=initial_gap,
        first_clear_plan_s=detours[0]["time_s"],
        first_clear_plan_centerline_gap_m=detours[0]["centerline_gap_m"],
        clear_plans_spanning_cart=len(detours),
        spanning_plans=spanning,
        committed_plan_s=committed[0]["time_s"],
        committed_plan_centerline_gap_m=committed[0]["centerline_gap_m"],
        executed_side=pass_side,
        pelvis_pass_s=float(time[crossing]),
        signed_lateral_offset_at_pass_m=float(across[crossing]),
        peak_abs_offset_from_start_goal_line_m=float(abs(across[active]).max()),
        peak_distance_to_original_polyline_m=float(deviations.max()),
        peak_distance_time_s=float(time[active][np.argmax(deviations)]),
        pelvis_path_gap_to_parked_footprint_m=actual_gap,
    )


def replay(folder, event, check):
    model = mj.MjModel.from_xml_path(str((folder / "scene.xml").resolve()))
    require(
        model.opt.timestep == 0.005
        and model.opt.integrator == mj.mjtIntegrator.mjINT_EULER,
        "Expected the 200 Hz Euler simulation",
    )
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    samples = dict(np.load(folder / "walk.npz", allow_pickle=False))
    np.testing.assert_array_equal(data.qpos, samples["initial_qpos"])
    actions = samples["ctrl_200hz"]
    require(
        len(actions) == check["steps"] == 4 * len(samples["time"]),
        "Missing replay states",
    )

    pelvis, obstacle = model.body("pelvis").id, model.body(cart.BODY).id
    require(
        model.body_mocapid[obstacle] == 0,
        "Cart is not the expected motion capture body",
    )
    np.testing.assert_array_equal(model.geom("cart_bumper").size[:2], event["half"])
    roots = model.body_rootid[model.geom_bodyid]
    robot = roots == pelvis
    solid = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
    robot_ids = np.flatnonzero(robot & solid).tolist()
    cart_ids = np.flatnonzero((roots == obstacle) & solid).tolist()
    pairs = [(a, b) for a in robot_ids for b in cart_ids]
    require(pairs, "No collision geometry on robot or cart")
    ground = model.geom("ldt_ground__slab").id
    feet = {model.body(side + "_ankle_roll_link").id for side in ("left", "right")}

    # Keep the simulator flags unchanged for deterministic integration.
    # Use native GJK instead of legacy libccd for the signed distance queries.
    query = copy.copy(model)
    query.opt.disableflags &= ~int(mj.mjtDisableBit.mjDSBL_NATIVECCD)
    query.opt.ccd_tolerance = 1e-10
    query.opt.ccd_iterations = 100
    time = np.arange(len(actions) + 1) * model.opt.timestep
    body = np.empty((len(time), 3))
    obstacle_xyz = np.empty_like(body)
    clearances = np.empty(len(time))
    best = math.inf
    limit = max(10.0, 2 * model.stat.extent)
    segment = np.empty(6)
    for i in range(len(time)):
        cart.place(data, data.time, event["trigger"])
        body[i] = data.qpos[:3]
        if i < len(actions):
            data.ctrl[:] = actions[i]
            mj.mj_step(model, data)
            if i % 4 == 3:
                j = i // 4
                require(
                    data.time == samples["time"][j]
                    and np.array_equal(data.qpos, samples["qpos"][j])
                    and np.array_equal(data.qvel, samples["qvel"][j]),
                    f"Physics replay mismatch at frame {j}",
                )
        else:
            mj.mj_fwdPosition(model, data)

        # Euler's geom transforms and contacts still refer to the pre-step
        # state. Include one extra forward pass above for the last endpoint.
        require(np.array_equal(data.xpos[pelvis], body[i]), "Stale pelvis position")
        obstacle_xyz[i] = data.xpos[obstacle]
        for c in data.contact:
            a, b = c.geom
            if robot[a] == robot[b]:
                continue
            if robot[a]:
                a, b = b, a
            require(
                a == ground and model.geom_bodyid[b] in feet,
                f"Unexpected external contact {a}, {b} at {time[i]} s",
            )

        gaps = [mj.mj_geomDistance(query, data, a, b, limit, None) for a, b in pairs]
        k = int(np.argmin(gaps))
        gap = clearances[i] = gaps[k]
        require(0 < gap < limit, f"Nonpositive or invalid clearance at {time[i]} s")
        if gap < best:
            best = gap
            r, g = pairs[k]
            mj.mj_geomDistance(query, data, r, g, limit, segment)

    truth = np.load(folder / "evaluation_only.npy", allow_pickle=False)
    ix = np.rint(truth[:, 0] / model.opt.timestep).astype(int)
    np.testing.assert_allclose(time[ix], truth[:, 0], atol=1e-8, rtol=0)
    np.testing.assert_allclose(body[ix], truth[:, 8:11], atol=1e-8, rtol=0)
    require(body[:, 2].min() >= 0.48, "Fall during physics replay")
    require(
        abs(math.dist(segment[:3], segment[3:]) - best) < 1e-5,
        "Distance and nearest points disagree",
    )
    moving = (time >= event["moving_at"]) & (time < event["parked_at"])
    np.testing.assert_allclose(obstacle_xyz[0], event["start"])
    np.testing.assert_allclose(obstacle_xyz[-1], event["end"])
    timeline = dict(
        time_s=time,
        pelvis_world_xyz_m=body,
        cart_world_xyz_m=obstacle_xyz,
        clearance_m=clearances,
    )
    metrics = dict(
        mujoco_version=mj.__version__,
        physics_hz=200,
        sampled_states=len(time),
        end_time_s=float(time[-1]),
        robot_collision_geoms=len(robot_ids),
        cart_collision_geoms=len(cart_ids),
        geom_pairs_per_state=len(pairs),
        minimum_clearance_m=best,
        closest_time_s=float(time[clearances.argmin()]),
        minimum_during_motion_m=float(clearances[moving].min()),
        nearest_robot_body=model.body(model.geom_bodyid[r]).name,
        nearest_cart_geom=model.geom(g).name,
        nearest_geom_ids=[r, g],
        nearest_segment_world_m=segment.reshape(2, 3).tolist(),
        minimum_pelvis_height_m=float(body[:, 2].min()),
        fallen=False,
        unexpected_external_contacts=0,
        cart_contacts=0,
    )
    return timeline, metrics


def audit_event(folder, reference):
    event = read_json(folder / "cart.json")
    commands = [
        json.loads(s) for s in (folder / "requests.jsonl").read_text().splitlines()
    ]
    forward = [x["t"] for x in commands if x["request"].get("cmd", [0.0])[0] > 0.01]
    require(
        forward and abs(forward[0] - event["trigger"]) < 1e-8,
        "Cart not triggered by first forward simulator command",
    )
    for key, value in cart.scenario(event["trigger"]).items():
        np.testing.assert_allclose(event[key], value, atol=1e-8, rtol=0)

    # These labels come from the raycaster, not the planner. Only aggregate
    # scan counts are recorded, so use no point identity for route scoring.
    scans = read_json(folder / "cart_hits.json")
    times = np.array([s["t"] for s in scans])
    hits = np.array([s["hits"] for s in scans])
    expected = reference["first_time_s"] - 0.095 + np.arange(reference["scans"]) * 0.1
    np.testing.assert_allclose(times, expected, atol=1e-7, rtol=0)
    require(
        np.issubdtype(hits.dtype, np.integer) and np.all(hits >= 0), "Bad ray counts"
    )
    moving = (times >= event["moving_at"] - 1e-8) & (times < event["parked_at"] - 1e-8)
    parked = times >= event["parked_at"] - 1e-8
    require(
        hits[moving].sum() > 0 and hits[parked].sum() > 0, "No lidar returns on cart"
    )
    event["lidar"] = dict(
        total_scans=len(scans),
        scans_with_hits=int((hits > 0).sum()),
        hits_while_moving=int(hits[moving].sum()),
        hits_after_parking=int(hits[parked].sum()),
    )
    return event


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--root", type=Path, required=True, help="Recorded survey and nav run"
    )
    parser.add_argument("--out", type=Path, help="Defaults to <root>/avoidance.json")
    parser.add_argument(
        "--series", type=Path, help="Optional NPZ of 200 Hz states and gaps"
    )
    args = parser.parse_args()
    folder = args.root / "nav"
    nav = navigation(folder)
    reference = truth_data(args.root / "survey")[-1]
    for key in ("origin_world_m", "initial_yaw_rad"):
        np.testing.assert_allclose(
            reference[key], nav["reference"][key], atol=1e-8, rtol=0
        )
    require(len(nav["goals"]) == 1, "Expected one navigation goal")
    goal = nav["goals"][0]
    require(goal["pelvis_error_m"] <= 0.15, "Physical pelvis missed target at receipt")
    event = audit_event(folder, nav["reference"])
    check = verify_physics(folder)
    timeline, clearance = replay(folder, event, check)
    plans = audit_paths(folder, reference, event, timeline)
    origin, rotation = map_transform(reference)
    final = (timeline["pelvis_world_xyz_m"][-1, :2] - origin) @ rotation
    goal["settled_pelvis_xy_m"] = final.tolist()
    goal["settled_pelvis_error_m"] = math.dist(final, goal["goal"][:2])
    require(goal["settled_pelvis_error_m"] <= 0.15, "Robot drifted after stop")
    report = dict(
        passed=True,
        method="Global plan centerlines vs final cart footprint. MuJoCo signed distances over all collision pairs at 5 ms states, not continuous swept volumes.",
        event=event,
        plans=plans,
        clearance=clearance,
        goal=goal,
        base_error=nav["base"],
        verified_replay=check,
    )
    text = json.dumps(report, allow_nan=False, indent=2)
    if args.series:
        np.savez_compressed(args.series, **timeline)
    (args.out or args.root / "avoidance.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
