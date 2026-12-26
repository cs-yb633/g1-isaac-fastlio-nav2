"""Deterministic, kinematic delivery cart for the furnished lab, in world metres."""

import argparse
import xml.etree.ElementTree as ET

BODY = "lab_cart"
START = (7.65, 3.37, 0.0)
END = (7.65, 1.54, 0.0)
HALF = (0.32, 0.40)
DELAY = 0.4
DURATION = 2.0


def body_id(model):
    """Only the dedicated cart fixture may control the first mocap slot."""
    if not model.nmocap:
        return None
    try:
        body = model.body(BODY)
    except KeyError:
        return None
    if body.mocapid[0] != 0:
        raise ValueError("The lab cart must use mocap slot 0")
    return body.id


def position(t, trigger):
    if trigger is None:
        return START
    s = min(1.0, max(0.0, (t - trigger - DELAY) / DURATION))
    u = s * s * (3.0 - 2.0 * s)
    return tuple(a + u * (b - a) for a, b in zip(START, END))


def place(data, t, trigger):
    data.mocap_pos[0] = position(t, trigger)


def scenario(trigger):
    return dict(
        trigger=trigger,
        start=START,
        end=END,
        half=HALF,
        moving_at=trigger + DELAY,
        parked_at=trigger + DELAY + DURATION,
    )


def vec(values):
    return " ".join(map(str, values))


def compose(src, dest):
    tree = ET.parse(src)
    world = tree.find("worldbody")
    if tree.find(".//body[@mocap='true']") is not None:
        raise ValueError("Expected a static lab with no mocap bodies")
    robot = world.find("body[@name='pelvis']")
    body = ET.Element("body", name=BODY, mocap="true", pos=vec(START))
    world.insert(list(world).index(robot), body)

    def part(name, pos, size, color, *, solid=False, kind="box", **kwargs):
        flag = str(int(solid))
        ET.SubElement(
            body,
            "geom",
            name=f"cart_{name}",
            type=kind,
            pos=vec(pos),
            size=vec(size),
            rgba=color + " 1",
            group="0" if solid else "1",
            contype=flag,
            conaffinity=flag,
            **kwargs,
        )

    dark = "0.095 0.12 0.16"
    orange = "1 0.30 0.035"
    white = "0.99 0.98 0.89"
    part("bumper", (0, 0, 0.20), (*HALF, 0.055), dark, solid=True)
    part("cargo", (0, 0, 0.645), (0.301, 0.38, 0.39), orange, solid=True)
    part("lid", (0, 0, 1.055), (0.315, 0.394, 0.02), dark, solid=True)
    part("top", (0, 0, 1.081), (0.277, 0.357, 0.006), orange)
    part("stripe", (0, 0, 0.835), (0.303, 0.382, 0.035), white)
    for i, x in enumerate((-0.261, 0.261)):
        part(f"rail{i}", (x, 0, 1.092), (0.016, 0.35, 0.009), dark)
        for j, y in enumerate((-0.296, 0.296)):
            part(
                f"wheel{i}{j}",
                (x, y, 0.09),
                (0.09, 0.044),
                dark,
                solid=True,
                kind="cylinder",
                quat="1 0 1 0",
            )
            part(
                f"hub{i}{j}",
                (x, y, 0.09),
                (0.043, 0.046),
                white,
                kind="cylinder",
                quat="1 0 1 0",
            )
    tree.write(dest, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("destination")
    args = parser.parse_args()
    compose(args.source, args.destination)
