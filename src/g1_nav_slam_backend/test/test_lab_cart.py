"""Exercise the cart fixture and its collision/scan contract without loading MuJoCo."""

import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import yaml

LAB = Path(__file__).resolve().parents[1] / "demo/lab/full"
spec = importlib.util.spec_from_file_location("cart", LAB / "avoidance/cart.py")
cart = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cart)


def test_cart_waits_for_motion_and_parks():
    trigger = 7.3
    event = cart.scenario(trigger)
    assert cart.position(60.0, None) == cart.START
    assert cart.position(event["moving_at"], trigger) == pytest.approx(cart.START)
    assert cart.position(event["parked_at"], trigger) == pytest.approx(cart.END)
    assert cart.position(60.0, trigger) == pytest.approx(cart.END)
    t = np.linspace(event["moving_at"], event["parked_at"], 101)
    positions = np.array([cart.position(v, trigger) for v in t])
    assert np.all(np.diff(positions[:, 1]) < 0)
    np.testing.assert_allclose(positions[50], np.mean([cart.START, cart.END], axis=0))


def test_cart_is_visible_to_raycast_and_classified_as_environment(tmp_path):
    source = tmp_path / "lab.xml"
    source.write_text('<mujoco><worldbody><body name="pelvis"/></worldbody></mujoco>')
    scene = tmp_path / "nav.xml"
    cart.compose(source, scene)
    world = ET.parse(scene).find("worldbody")
    assert [b.get("name") for b in world] == [cart.BODY, "pelvis"]
    assert world[0].get("mocap") == "true"
    for g in world[0].findall("geom"):
        visible = g.get("group") == "0"
        assert (g.get("contype") == "1") == (g.get("conaffinity") == "1") == visible
    bumper = world[0].find("geom[@name='cart_bumper']")
    assert bumper.get("group") == "0"
    assert tuple(map(float, bumper.get("size").split()[:2])) == cart.HALF
    assert ET.parse(source).find(".//body[@mocap]") is None
    with pytest.raises(ValueError):
        cart.compose(scene, tmp_path / "duplicate.xml")


def test_cart_profile_keeps_downstream_limits_and_collision_checks():
    patch = yaml.safe_load((LAB / "avoidance/nav2.yaml").read_text())
    assert set(patch) == {"controller_server", "global_costmap"}
    controller = patch["controller_server"]["ros__parameters"]
    assert controller["controller_frequency"] == 10.0
    assert set(controller["FollowPath"]) == {"max_angular_accel"}
    assert set(patch["global_costmap"]["global_costmap"]["ros__parameters"]) == {
        "update_frequency"
    }


@pytest.mark.parametrize(
    "path,inside,gap",
    [
        ([[-2, 0], [2, 0]], 2, 0),  # Neither sample is inside the box.
        ([[0, 0], [0, 0], [2, 0]], 1, 0),
        ([[-2, 0], [0, 2]], 0, 0),  # Touch one corner.
        ([[-2, 2], [2, 2]], 0, 1),
        ([[0, 3], [3, 0]], 0, 1 / np.sqrt(2)),  # Closest to a corner between samples.
        ([[2, 2], [2, 2]], 0, np.sqrt(2)),
    ],
)
def test_plan_clearance_uses_full_segments(path, inside, gap):
    spec = importlib.util.spec_from_file_location(
        "path_geometry", LAB / "avoidance/path_geometry.py"
    )
    geometry = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(geometry)
    measured = geometry.box_distance(
        np.array(path, dtype=float), np.zeros(2), np.ones(2)
    )
    assert measured == pytest.approx((inside, gap))
