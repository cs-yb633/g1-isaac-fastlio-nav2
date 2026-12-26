"""Three articulated, kinematic pedestrians. All positions are in lab world metres."""

import argparse
import math
import os
import xml.etree.ElementTree as ET

NAMES = ("coral", "teal", "violet")
# x, starting y, far y, cruise speed, delay, time to turn, body scale
ROUND_TRIP = (
    (6.91, 3.25, -2.05, 0.74, 0.0, 1.10, 0.98),
    (7.72, 0.08, 3.80, 1.10, 0.55, 1.15, 1.04),
    (8.53, 2.88, -1.08, 0.80, 3.15, 1.12, 1.0),
)
CONTINUOUS = (
    (6.91, 3.65, -1.90, 1.02, 0.0, 1.10, 0.98),
    (7.72, 0.08, 4.45, 0.95, 0.55, 1.15, 1.04),
    (8.53, 2.88, -1.08, 0.92, 0.20, 1.12, 1.0),
)
REPEAT = os.environ.get("G1_LAB_CONTINUOUS") == "1"
LANES = CONTINUOUS if REPEAT else ROUND_TRIP
RAMP = 0.42
SHIRTS = ("0.95 0.205 0.075", "0.015 0.57 0.56", "0.45 0.23 0.83")
SKIN = ("0.84 0.54 0.37", "0.61 0.35 0.22", "0.90 0.67 0.52")
HAIR = ("0.11 0.06 0.04", "0.06 0.05 0.05", "0.23 0.11 0.05")
PANTS = ("0.10 0.15 0.24", "0.12 0.14 0.19", "0.17 0.20 0.30")
SOLE = "0.93 0.95 0.97"


def scenario(trigger):
    return dict(trigger=trigger, names=NAMES, lanes=LANES, ramp=RAMP)


def _smooth(u):
    return u * u * (3 - 2 * u)


def _walk(lane, t, trigger):
    """Trapezoidal travel speed and a half turn at each end, independent of the robot."""
    x, start, end, speed, delay, turn, scale = lane
    elapsed = 0 if trigger is None else max(0, t - trigger - delay)
    length = abs(end - start)
    duration = length / speed + RAMP
    if not REPEAT:
        elapsed = min(elapsed, 2 * duration + turn)
    count, u = divmod(elapsed, duration + turn)
    reverse = int(count) % 2
    if reverse:
        start, end = end, start
    if u < RAMP:
        d = speed * u**2 / (2 * RAMP)
    elif u < duration - RAMP:
        d = speed * (u - RAMP * 0.5)
    else:
        d = length - speed * max(0, duration - u) ** 2 / (2 * RAMP)
    direction = 1 if end > start else -1
    pivot = _smooth(max(0, (u - duration) / turn))
    yaw = direction * math.pi * (0.5 - pivot)
    return x, start + direction * d, yaw, d, length, scale, pivot


def positions(t, trigger):
    return [_walk(lane, t, trigger)[:2] for lane in LANES]


def _parts(state):
    """Solve sagittal leg IK between the hips and alternating planted feet."""
    x, y, yaw, distance, length, scale, pivot = state
    c, s = math.cos(yaw), math.sin(yaw)
    cq, sq = math.cos(yaw / 2), math.sin(yaw / 2)
    steps = round(length / (0.51 * scale))
    step = length / steps / scale
    phase = min(steps, distance / (scale * step))
    k = int(phase + 0.5)
    begin, end = max(0, k - 0.5), min(steps, k + 0.5)
    u = (phase - begin) / (end - begin)
    swing = max(0, k - 1) + _smooth(u) * (min(steps, k + 1) - max(0, k - 1))
    lift = math.sin(math.pi * u) ** 2
    hip = 0.902 + 0.019 * lift
    sway = 0.017 * math.sin(math.pi * phase)

    def segment(name, f, side, z, pitch=0.0):
        a, b = math.cos(pitch / 2), math.sin(pitch / 2)
        pos = (
            x + scale * (c * f - s * side),
            y + scale * (s * f + c * side),
            scale * z,
        )
        return name, pos, (cq * a, -sq * b, cq * b, sq * a)

    yield segment("torso", 0, sway, hip)
    for index, sign in enumerate((1, -1)):
        tag = "left_" if index == 0 else "right_"
        side = 0.096 * sign
        moving = k % 2 == index
        f = ((swing if moving else k) - phase) * step
        rise = 0.085 * lift if moving else 0.0
        if 0 < pivot < 1:
            rise += 0.055 * math.sin(math.pi * min(1, max(0, pivot * 2 - index))) ** 2
        ankle = 0.085 + rise
        dz = hip - ankle
        span = math.hypot(f, dz)
        bend = math.sqrt(max(0, 0.44**2 - 0.25 * span**2))
        knee_x = f / 2 + bend * dz / span
        knee_z = (hip + ankle) / 2 + bend * f / span
        yield segment(
            tag + "thigh",
            knee_x / 2,
            side,
            (hip + knee_z) / 2,
            math.atan2(-knee_x, hip - knee_z),
        )
        yield segment(
            tag + "shin",
            (knee_x + f) / 2,
            side,
            (knee_z + ankle) / 2,
            math.atan2(knee_x - f, knee_z - ankle),
        )
        yield segment(tag + "shoe", f, side, ankle)
        shoulder = hip + 0.467
        side = sign * 0.225 + sway
        # Opposite arm and leg advance together. Keep the elbow slightly flexed.
        arm = 1.18 * f + 0.105
        elbow_x = -0.30 * math.sin(arm)
        elbow_z = shoulder - 0.30 * math.cos(arm)
        yield segment(tag + "sleeve", elbow_x / 2, side, (shoulder + elbow_z) / 2, arm)
        forearm = arm - 0.40
        yield segment(
            tag + "forearm",
            elbow_x - 0.134 * math.sin(forearm),
            side,
            elbow_z - 0.134 * math.cos(forearm),
            forearm,
        )


def frames(t, trigger):
    for who, lane in zip(NAMES, LANES):
        for part, pos, quat in _parts(_walk(lane, t, trigger)):
            yield who + "_" + part, pos, quat


def place(data, t, trigger):
    for i, (_, pos, quat) in enumerate(frames(t, trigger)):
        data.mocap_pos[i] = pos
        data.mocap_quat[i] = quat


def body_groups(model):
    """Map each pedestrian body to its actor index, leaving other bodies unlabelled."""
    if not model.nmocap:
        return {}
    names = [name for name, _, _ in frames(0, None)]
    if model.body(model.body_mocapid.tolist().index(0)).name != names[0]:
        return {}
    result = {}
    for i, name in enumerate(names):
        b = model.body(name)
        if b.mocapid[0] != i:
            raise ValueError("Unexpected mocap order")
        result[b.id] = NAMES.index(name.split("_")[0])
    return result


def _vec(values):
    return " ".join(map(str, values))


def compose(source, destination):
    tree = ET.parse(source)
    world = tree.find("worldbody")
    pelvis = world.find("body[@name='pelvis']")
    if pelvis is None or tree.find(".//body[@mocap='true']") is not None:
        raise ValueError("Expected the original lab and G1 survey scene")
    offset = list(world).index(pelvis)
    for i, (name, pos, quat) in enumerate(frames(0, None)):
        who, part = name.split("_", 1)
        j = NAMES.index(who)
        scale = LANES[j][-1]
        skin, shirt, hair, pants = SKIN[j], SHIRTS[j], HAIR[j], PANTS[j]
        body = ET.Element(
            "body", name=name, mocap="true", pos=_vec(pos), quat=_vec(quat)
        )
        world.insert(offset + i, body)

        def geom(label, kind, xyz, size, color, solid=True):
            flag = "1" if solid else "0"
            ET.SubElement(
                body,
                "geom",
                name=name + "_" + label,
                type=kind,
                pos=_vec(v * scale for v in xyz),
                size=_vec(v * scale for v in size),
                group="0" if solid else "1",
                contype=flag,
                conaffinity=flag,
                rgba=color + " 1",
            )

        if part == "torso":
            geom("hips", "ellipsoid", (0, 0, 0.012), (0.131, 0.18, 0.13), pants)
            geom("top", "ellipsoid", (0.015, 0, 0.287), (0.145, 0.207, 0.289), shirt)
            geom("waist", "ellipsoid", (0, 0, 0.141), (0.14, 0.183, 0.196), shirt)
            geom("neck", "capsule", (0.015, 0, 0.55), (0.066, 0.060), skin)
            geom("face", "ellipsoid", (0.033, 0, 0.697), (0.113, 0.096, 0.145), skin)
            geom("hair", "ellipsoid", (0.005, 0, 0.771), (0.127, 0.106, 0.098), hair)
            geom(
                "back",
                "ellipsoid",
                (-0.047, 0, 0.704),
                (0.075, 0.104, 0.123),
                hair,
                False,
            )
            geom("nose", "sphere", (0.14, 0, 0.692), (0.018,), skin, False)
            for sign, side in ((-1, "r"), (1, "l")):
                geom(
                    "ear" + side,
                    "sphere",
                    (0.008, sign * 0.093, 0.693),
                    (0.023,),
                    skin,
                    False,
                )
                geom(
                    "eye" + side,
                    "sphere",
                    (0.132, sign * 0.035, 0.722),
                    (0.009,),
                    hair,
                    False,
                )
            if j == 2:
                geom("bun", "sphere", (-0.128, 0, 0.747), (0.066,), hair)
        elif part.endswith("thigh"):
            geom("upper", "capsule", (0, 0, 0), (0.087, 0.155), pants)
        elif part.endswith("shin"):
            geom("lower", "capsule", (0, 0, 0), (0.068, 0.167), pants)
        elif part.endswith("shoe"):
            geom("sole", "box", (0.052, 0, -0.065), (0.132, 0.058, 0.020), SOLE)
            geom(
                "trainer", "ellipsoid", (0.043, 0, -0.013), (0.141, 0.064, 0.061), shirt
            )
        elif part.endswith("sleeve"):
            geom("arm", "capsule", (0, 0, 0), (0.068, 0.115), shirt)
            geom("cuff", "cylinder", (0, 0, -0.102), (0.069, 0.016), SOLE, False)
        else:
            geom("forearm", "capsule", (0, 0, 0), (0.049, 0.11), skin)
            geom("hand", "ellipsoid", (0, 0, -0.168), (0.059, 0.046, 0.088), skin)
    tree.write(destination, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("destination")
    args = parser.parse_args()
    compose(args.source, args.destination)
