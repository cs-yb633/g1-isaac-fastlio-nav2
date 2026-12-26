"""Offline 200 Hz clearance, crossing and response checks for a recorded G1 run.

Run in the physics worker's Python environment. No simulator ground truth, actor
IDs or schedules are used to send commands. All measurements are retrospective.
"""

import argparse
import copy
import itertools
import json
import math
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
import people
from scipy.spatial.distance import cdist
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from avoidance.path_geometry import point_to_path
from evaluate import navigation, read_json, require, truth_data, verify_physics

HZ = 200
NAMES = tuple(people.NAMES)


def aabb(model, data, ids):
    """Rotate local bounding boxes into conservative world-axis bounds."""
    local = model.geom_aabb[ids]
    axes = data.geom_xmat[ids].reshape(-1, 3, 3)
    center = data.geom_xpos[ids] + (axes @ local[:, :3, None])[..., 0]
    half = (abs(axes) @ local[:, 3:, None])[..., 0] + 1e-7
    return center - half, center + half


def nearest(model, data, a, b, lower, incumbent=math.inf):
    """Search all pairs capable of improving the current minimum."""
    best = incumbent
    pair = None
    if not np.isfinite(best):
        i, j = np.unravel_index(lower.argmin(), lower.shape)
        pair = int(a[i]), int(b[j])
        best = mj.mj_geomDistance(model, data, *pair, 2 * model.stat.extent, None)
        require(0 < best < 2 * model.stat.extent, f"Invalid distance {best} for {pair}")
    for i, j in zip(*np.nonzero(lower <= best + 1e-7)):
        ids = int(a[i]), int(b[j])
        gap = mj.mj_geomDistance(model, data, *ids, best + 1e-6, None)
        require(gap > 0, f"Contact or penetration on {ids} at {data.time:.3f} s")
        if gap < best:
            best, pair = gap, ids
    return best, pair


class Distances:
    """An independent collision audit, including mocap vs static objects."""

    def __init__(self, model, data):
        # Integrate with the original flags. Use native GJK only on the query
        # copy because legacy libccd can give inaccurate separation distances.
        self.model = copy.copy(model)
        self.model.opt.disableflags &= ~int(mj.mjtDisableBit.mjDSBL_NATIVECCD)
        self.model.opt.ccd_tolerance = 1e-10
        self.model.opt.ccd_iterations = 100
        bodies = model.geom_bodyid
        self.pelvis = model.body("pelvis").id
        self.robot = model.body_rootid[bodies] == self.pelvis
        self.floor = model.geom("ldt_ground__slab").id
        self.feet = {
            model.body(side + "_ankle_roll_link").id for side in ("left", "right")
        }
        solid = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
        self.g1 = np.flatnonzero(self.robot & solid)
        actors = people.body_groups(model)
        actor_ids = np.array([actors.get(b, -1) for b in bodies])
        self.groups = [
            np.flatnonzero(solid & (actor_ids == i)) for i in range(len(NAMES))
        ]
        self.humans = np.concatenate(self.groups)
        require(
            len(NAMES) == 3 and len(self.g1) and all(map(len, self.groups)),
            "Expected G1 and three pedestrians with collision geometry",
        )
        np.testing.assert_array_equal(
            np.sort(self.humans),
            np.flatnonzero(solid & (model.body_mocapid[bodies] >= 0)),
        )
        scene = solid & ~self.robot
        scene[self.humans] = False
        scene[self.floor] = False
        self.static = np.flatnonzero(scene)
        require(
            np.all(model.body_weldid[bodies[self.static]] == 0),
            "Non-static lab fixture",
        )
        self.lo, self.hi = aabb(model, data, self.static)
        self.closest = {
            name: {"minimum_clearance_m": math.inf, "collision_geoms": len(ids)}
            for name, ids in zip(NAMES, self.groups)
        }
        self.scene_gap = self.person_gap = math.inf

    def measure(self, data, t):
        m = self.model
        for contact in data.contact:
            a, b = contact.geom
            if self.robot[a] == self.robot[b]:
                continue
            if self.robot[a]:
                a, b = b, a
            require(
                a == self.floor and m.geom_bodyid[b] in self.feet,
                f"Unexpected G1 contact {a}, {b} at {t} s",
            )

        # The bounding-sphere distance is a lower bound. Use it only to reject
        # pairs, never as the reported distance. Repeat independently per actor.
        xyz = data.geom_xpos
        radius = m.geom_rbound

        def bounds(a, b):
            return cdist(xyz[a], xyz[b]) - radius[a, None] - radius[b]

        gaps = []
        for name, ids in zip(NAMES, self.groups):
            gap, pair = nearest(m, data, self.g1, ids, bounds(self.g1, ids))
            gaps.append(gap)
            rec = self.closest[name]
            if gap < rec["minimum_clearance_m"]:
                line = np.empty(6)
                mj.mj_geomDistance(
                    m,
                    data,
                    *sorted(pair, key=m.geom_type.__getitem__),
                    2 * m.stat.extent,
                    line,
                )
                # MuJoCo 3.3.4 orders from/to by geometry type. Request the
                # sorted pair explicitly, then restore G1 as the first point.
                line = line.reshape(2, 3)
                if m.geom_type[pair[0]] > m.geom_type[pair[1]]:
                    line = line[::-1]
                rec.update(
                    minimum_clearance_m=gap,
                    closest_time_s=t,
                    nearest_robot_body=m.body(m.geom_bodyid[pair[0]]).name,
                    nearest_person_body=m.body(m.geom_bodyid[pair[1]]).name,
                    nearest_geom_ids=pair,
                    nearest_segment_world_m=line.tolist(),
                )

        # MuJoCo need not generate contacts for two kinematically placed
        # bodies. Explicitly measure both person/person and person/lab gaps.
        for a, b in itertools.combinations(self.groups, 2):
            self.person_gap, _ = nearest(m, data, a, b, bounds(a, b), self.person_gap)

        lo, hi = aabb(m, data, self.humans)
        # Support on the ground slab is allowed. Reject penetration even when
        # mocap bodies do not generate any physics contacts.
        for g in self.humans[lo[:, 2] <= 0.0001]:
            gap = mj.mj_geomDistance(m, data, int(g), self.floor, 0.01, None)
            require(
                gap >= -1e-6, f"Pedestrian through floor at {t} s, geom {g}, gap {gap}"
            )
        candidates = np.all(
            (self.lo <= hi.max(axis=0) + self.scene_gap)
            & (self.hi >= lo.min(axis=0) - self.scene_gap),
            axis=1,
        )
        if candidates.any():
            # L-infinity separation of enclosing boxes bounds Euclidean gap.
            lower = np.maximum(
                lo[:, None] - self.hi[candidates], self.lo[candidates] - hi[:, None]
            ).max(axis=2)
            self.scene_gap, _ = nearest(
                m, data, self.humans, self.static[candidates], lower, self.scene_gap
            )
        return gaps


def replay(folder, event, check):
    model = mj.MjModel.from_xml_path(str((folder / "scene.xml").resolve()))
    require(
        model.opt.timestep == 1 / HZ
        and model.opt.integrator == mj.mjtIntegrator.mjINT_EULER,
        "Expected the 200 Hz Euler simulation",
    )
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    log = dict(np.load(folder / "walk.npz", allow_pickle=False))
    np.testing.assert_array_equal(data.qpos, log["initial_qpos"])
    actions = log["ctrl_200hz"]
    require(
        len(actions) == check["steps"] == 4 * len(log["time"]), "Incomplete physics log"
    )
    distances = Distances(model, data)
    ts = np.arange(len(actions) + 1) / HZ
    pelvis = np.empty((len(ts), 3))
    xy = np.empty((len(ts), len(NAMES), 2))
    gaps = np.empty((len(ts), len(NAMES)))
    for i, t in enumerate(ts):
        people.place(data, data.time, event["trigger"])
        xy[i] = people.positions(data.time, event["trigger"])
        pelvis[i] = data.qpos[:3]
        if i < len(actions):
            data.ctrl[:] = actions[i]
            mj.mj_step(model, data)
            if i % 4 == 3:
                j = i // 4
                require(
                    data.time == log["time"][j]
                    and np.array_equal(data.qpos, log["qpos"][j])
                    and np.array_equal(data.qvel, log["qvel"][j]),
                    f"Physics replay mismatch at frame {j}",
                )
        else:
            mj.mj_fwdPosition(model, data)
        # Euler geometries and contacts still describe the pre-step state.
        # Evaluate once more above for the final endpoint after StopMove.
        require(
            np.array_equal(data.xpos[distances.pelvis], pelvis[i]), "Stale geometry"
        )
        gaps[i] = distances.measure(data, t)

    truth = np.load(folder / "evaluation_only.npy", allow_pickle=False)
    idx = np.rint(truth[:, 0] * HZ).astype(int)
    np.testing.assert_allclose(ts[idx], truth[:, 0], atol=1e-8, rtol=0)
    np.testing.assert_allclose(pelvis[idx], truth[:, 8:11], atol=1e-8, rtol=0)
    require(pelvis[:, 2].min() >= 0.48, "Fall during replay")
    for rec in distances.closest.values():
        require(
            abs(math.dist(*rec["nearest_segment_world_m"]) - rec["minimum_clearance_m"])
            < 1e-5,
            "Inconsistent closest points",
        )
    i, j = np.unravel_index(gaps.argmin(), gaps.shape)
    metrics = {
        "mujoco_version": mj.__version__,
        "physics_hz": HZ,
        "sampled_states": len(ts),
        "end_time_s": ts[-1],
        "minimum_clearance_m": gaps[i, j],
        "closest_time_s": ts[i],
        "closest_person": NAMES[j],
        "robot_collision_geoms": len(distances.g1),
        "scene_collision_geoms_excluding_floor": len(distances.static),
        "minimum_person_scene_m": distances.scene_gap,
        "minimum_person_person_m": distances.person_gap,
        "minimum_pelvis_height_m": pelvis[:, 2].min(),
        "fallen": False,
        "unexpected_external_contacts": 0,
    }
    series = {
        "time_s": ts,
        "pelvis_world_xyz_m": pelvis,
        "people_world_xy_m": xy,
        "clearance_m": gaps,
        "names": np.asarray(NAMES),
    }
    return series, metrics, distances.closest


def audit_logs(folder, reference):
    requests = [
        json.loads(s) for s in (folder / "requests.jsonl").read_text().splitlines()
    ]
    forward = [r["t"] for r in requests if r["request"].get("cmd", [0])[0] > 0.01]
    event = read_json(folder / "people.json")
    require(
        forward and abs(forward[0] - event["trigger"]) < 1e-8, "Wrong motion trigger"
    )
    expected = json.loads(json.dumps(people.scenario(event["trigger"])))
    require(
        event == expected, "Recorded pedestrian schedule differs from the replay model"
    )
    scans = read_json(folder / "people_hits.json")
    ts = np.array([r["t"] for r in scans])
    hits = np.array([r["hits"] for r in scans])
    np.testing.assert_allclose(
        ts,
        reference["first_time_s"] - 0.095 + np.arange(reference["scans"]) * 0.1,
        atol=1e-7,
        rtol=0,
    )
    require(
        hits.shape == (len(ts), len(NAMES))
        and np.issubdtype(hits.dtype, np.integer)
        and np.all(hits >= 0),
        "Invalid raycast hit counts",
    )
    rows = [json.loads(s) for s in (folder / "track.jsonl").read_text().splitlines()]
    for field in ("raw_cmd", "smoothed", "final_cmd"):
        commands = np.array([r[field] for r in rows])
        require(
            commands.shape == (len(rows), 3) and np.isfinite(commands).all(),
            f"Invalid {field}",
        )
    # The first three scans initialize FAST-LIO. Each later track row ends
    # at scan start + 94.999 ms. Its cmd was already applied at scan start.
    np.testing.assert_allclose(
        ts[3:], [r["t"] - 0.095 for r in rows], atol=2e-6, rtol=0
    )
    np.testing.assert_array_equal(
        [r["cmd"] for r in rows[1:]], [r["final_cmd"] for r in rows[:-1]]
    )
    return event, ts[3:], hits[3:], rows


def crossings(time, xy, path):
    """Intersect each vertical pedestrian track with the actual world-frame plan.

    Half-open segments count vertex hits only once. Interpolate crossings
    between physics states and label the direction in the plan's frame.
    """
    x = xy[0, 0]
    require(np.max(abs(xy[:, 0] - x)) < 1e-7, "Expected a fixed world-x crossing lane")
    left = path[:, 0] < x
    events = []
    for i in np.flatnonzero(left[1:] != left[:-1]):
        dx, dy = path[i + 1] - path[i]
        y = path[i, 1] + dy * (x - path[i, 0]) / dx
        below = xy[:, 1] < y
        for j in np.flatnonzero(below[1:] != below[:-1]):
            step = xy[j + 1, 1] - xy[j, 1]
            t = time[j] + (time[j + 1] - time[j]) * (y - xy[j, 1]) / step
            events.append(
                {
                    "time_s": t,
                    "xy_world_m": [x, y],
                    "direction": "right_to_left" if step * dx > 0 else "left_to_right",
                }
            )
    return sorted(events, key=lambda r: r["time_s"])


def audit_crossings(rows, event, goal, series, records, ts, hits, origin, rot):
    first = next(r for r in rows if r["plan"])
    path = np.array(first["plan"]) @ rot.T + origin
    require(
        first["t"] < event["trigger"], "No initial plan before first forward command"
    )
    direction = path[-1] - path[0]
    require(np.linalg.norm(direction) > 0, "Degenerate initial plan")
    direction /= np.linalg.norm(direction)
    time = series["time_s"]
    active = (time >= first["t"]) & (time <= goal["time_s"])
    pelvis = series["pelvis_world_xyz_m"][:, :2]
    all_events = []
    moving = (ts >= event["trigger"] - 1e-8) & (ts < goal["time_s"])
    for k, name in enumerate(NAMES):
        xy = series["people_world_xy_m"][:, k]
        trips = crossings(time[active], xy[active], path)
        for trip in trips:
            t = trip["time_s"]
            j = round(t * HZ)
            trip["clearance_m"] = series["clearance_m"][j, k]
            trip["ahead_m"] = (xy[j] - pelvis[j]) @ direction
            trip["lidar_hits_around_crossing"] = int(
                hits[abs(ts + 0.05 - t) <= 0.25, k].sum()
            )
            all_events.append(dict(person=name, **trip))
        observed = hits[moving, k]
        require(
            observed.sum() > 0 and any(r["lidar_hits_around_crossing"] for r in trips),
            f"No recorded ray hits around {name} crossings",
        )
        records[name].update(
            crossings=trips,
            crossing_count=len(trips),
            lidar_hits_during_navigation=int(observed.sum()),
            scans_with_hits=int(np.count_nonzero(observed)),
        )
    repeated = [
        name
        for name in NAMES
        if len({c["direction"] for c in records[name]["crossings"]}) == 2
    ]
    require(
        len(repeated) == len(NAMES), "Each actor must cross both ways before arrival"
    )
    plans = {
        "original_plan_s": first["t"],
        "plans_recorded": sum(r["plan"] is not None for r in rows),
        "crossings_before_arrival": len(all_events),
        "crossings_ahead": sum(int(r["ahead_m"] > 0) for r in all_events),
        "people_crossing_both_ways": repeated,
        "peak_distance_to_original_polyline_m": point_to_path(
            pelvis[active], path
        ).max(),
    }
    return plans, all_events, direction


def audit_responses(rows, ts, hits, events, series, goal, direction):
    """Find low-speed episodes bounded by forward travel during a nearby crossing.

    The timestamps are FIFO request times. A zero forward command does not
    imply a motionless pelvis. Report stop, rotation and recovery separately.
    """
    cmd = np.array([r["cmd"] for r in rows])
    vx = cmd[:, 0]
    raw, smooth, final = [
        np.array([r[key][0] for r in rows])
        for key in ("raw_cmd", "smoothed", "final_cmd")
    ]
    pelvis = series["pelvis_world_xyz_m"][:, :2]
    edges = np.diff(np.r_[0, (abs(vx) < 0.15).astype(int), 0])
    responses = []
    for a, b in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        if not a or b == len(ts) or b - a < 3 or min(vx[a - 1], vx[b]) < 0.15:
            continue
        start, end = ts[a], ts[b]
        if end >= goal["time_s"]:
            continue
        # Require evidence of a visible crossing in front, and subsequent
        # progress in world coordinates, not merely the last goal stop.
        nearby = [
            e
            for e in events
            if start <= e["time_s"] < end
            and 0 < e["ahead_m"] < 2
            and e["lidar_hits_around_crossing"]
        ]
        if not nearby:
            continue
        nearest = min(nearby, key=lambda e: e["clearance_m"])
        j = NAMES.index(nearest["person"])
        resumed = round(end * HZ)
        after = round(min(goal["time_s"], end + 1.5) * HZ)
        progress = (pelvis[after] - pelvis[resumed]) @ direction
        if progress <= 0.05:
            continue
        low = slice(a, b)
        # The monitor's input and output are sampled together at scan end.
        samples = slice(a - 1, b - 1)
        # Accept a stop only if all velocity components are zero for at
        # least three consecutive 100 ms commands. A stationary heading
        # adjustment or an end-of-mission stop cannot satisfy this check.
        stopped = np.max(abs(cmd[low]), axis=1) < 1e-6
        changes = np.diff(np.r_[0, stopped.astype(int), 0])
        starts = np.flatnonzero(changes == 1)
        lengths = np.flatnonzero(changes == -1) - starts
        if not len(starts) or lengths.max() < 3 or not hits[low, j].sum():
            continue
        longest = int(np.argmax(lengths))
        first = round(ts[a + starts[longest]] * HZ)
        last = first + int(lengths[longest]) * 20
        drift = np.linalg.norm(pelvis[last] - pelvis[first])

        responses.append(
            {
                "person": nearest["person"],
                "slow_s": start,
                "resume_s": end,
                "crossing_s": nearest["time_s"],
                "stop_s": ts[a + starts[0]],
                "zero_forward_s": int(np.count_nonzero(abs(vx[low]) <= 0.01)) / 10,
                "zero_twist_s": int(stopped.sum()) / 10,
                "longest_zero_twist_s": int(lengths[longest]) / 10,
                "pelvis_displacement_during_longest_stop_m": drift,
                "prior_vx_mps": vx[a - 1],
                "minimum_abs_vx_mps": abs(vx[low]).min(),
                "resumed_vx_mps": vx[b],
                "progress_after_resume_m": progress,
                "hits_during_episode": int(hits[low, j].sum()),
                "max_raw_vx_mps": raw[samples].max(),
                "max_smoothed_vx_mps": smooth[samples].max(),
                "monitor_stop_samples": int(
                    np.sum((smooth[samples] > 0.01) & (abs(final[samples]) <= 0.01))
                ),
                "monitor_slow_samples": int(
                    np.sum(
                        (final[samples] > 0.01)
                        & (smooth[samples] - final[samples] > 0.01)
                    )
                ),
            }
        )
    return responses


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--out", type=Path, help="Defaults to <root>/pedestrians.json")
    parser.add_argument(
        "--series", type=Path, help="Optional 200 Hz NPZ with per-person distances"
    )
    args = parser.parse_args()
    folder = args.root / "nav"
    nav = navigation(folder)
    reference = truth_data(args.root / "survey")[-1]
    for key in ("origin_world_m", "initial_yaw_rad"):
        np.testing.assert_allclose(
            reference[key], nav["reference"][key], atol=1e-8, rtol=0
        )
    origin = np.array(reference["origin_world_m"][:2])
    rot = Rotation.from_euler("z", reference["initial_yaw_rad"]).as_matrix()[:2, :2]
    require(len(nav["goals"]) == 1, "Expected a single navigation goal")
    goal = nav["goals"][0]
    # navigation() already matches the goal pose and status to track.jsonl
    # and enforces 0.15 m / 0.24 rad. Also verify the exported receipt fields.
    receipt = read_json(folder / "result.json")["goals"][0]
    np.testing.assert_allclose(
        [receipt["error_m"], receipt["yaw_error_rad"]],
        [goal["estimate_error_m"], math.radians(goal["estimate_yaw_error_deg"])],
        atol=1e-8,
        rtol=0,
    )
    require(
        goal["status"] == 4 and goal["pelvis_error_m"] <= 0.15,
        "Missing success or physical target miss",
    )
    event, ts, hits, rows = audit_logs(folder, nav["reference"])
    check = verify_physics(folder)
    series, clearance, records = replay(folder, event, check)
    final = (series["pelvis_world_xyz_m"][-1, :2] - origin) @ rot
    goal["settled_pelvis_xy_m"] = final.tolist()
    goal["settled_pelvis_error_m"] = math.dist(final, goal["goal"][:2])
    require(goal["settled_pelvis_error_m"] <= 0.15, "Robot drifted after stop")
    plans, events, direction = audit_crossings(
        rows, event, goal, series, records, ts, hits, origin, rot
    )
    responses = audit_responses(rows, ts, hits, events, series, goal, direction)
    require(
        len(responses) >= 2,
        "Expected at least two distinct stops followed by forward progress near visible crossings",
    )
    report = {
        "passed": True,
        "method": "MuJoCo collision geometry at 5 ms intervals. Pedestrian lane centers cross the first global plan before goal receipt.",
        "event": event,
        "plans": plans,
        "people": records,
        "clearance": clearance,
        "responses": responses,
        "goal": goal,
        "base_error": nav["base"],
        "verified_replay": check,
    }
    text = json.dumps(report, indent=2, allow_nan=False)
    if args.series:
        np.savez_compressed(args.series, **series)
    (args.out or args.root / "pedestrians.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
