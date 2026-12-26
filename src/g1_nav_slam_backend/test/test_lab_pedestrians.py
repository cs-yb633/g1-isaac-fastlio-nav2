"""Pedestrian motion, scene and Nav2 contracts without MuJoCo or ROS drivers."""

import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import yaml

LAB = Path(__file__).resolve().parents[1] / "demo/lab/full"
spec = importlib.util.spec_from_file_location("people", LAB / "pedestrians/people.py")
people = importlib.util.module_from_spec(spec)
spec.loader.exec_module(people)


@pytest.fixture
def crossing(monkeypatch):
    monkeypatch.setattr(people, "REPEAT", False)
    monkeypatch.setattr(people, "LANES", people.ROUND_TRIP)
    return people


def test_crossings_are_independent_of_absolute_start_time(crossing):
    start = np.array(crossing.positions(0, None))
    np.testing.assert_array_equal(crossing.positions(100, None), start)
    np.testing.assert_array_equal(crossing.positions(6.99, 7), start)
    times = np.arange(0, 25, 0.01)
    positions = np.array([crossing.positions(t + 7, 7) for t in times])
    np.testing.assert_allclose(positions, [crossing.positions(t + 9, 9) for t in times])
    np.testing.assert_allclose(positions[-1], start)
    for i, (x, _, far, speed, *_) in enumerate(crossing.LANES):
        np.testing.assert_allclose(positions[:, i, 0], x)
        y = positions[:, i, 1]
        assert np.min(abs(y - far)) < 1e-8
        assert np.max(abs(np.diff(y))) <= speed * 0.01 + 1e-10
        # Both directions through the middle of the lab.
        assert np.count_nonzero(np.diff(y > 1.9)) == 2


def test_continuous_fixture_keeps_crossing_after_a_round_trip(monkeypatch):
    monkeypatch.setattr(people, "REPEAT", True)
    monkeypatch.setattr(people, "LANES", people.CONTINUOUS)
    ys = np.array([people.positions(t, 0) for t in np.arange(0, 40, 0.05)])[:, :, 1]
    assert np.all(np.count_nonzero(np.diff(ys > 1.9, axis=0), axis=0) >= 4)


def test_body_transforms_and_ground_support(crossing):
    for t in np.arange(0, 19, 0.037):
        parts = list(crossing.frames(t, 0))
        assert len({name for name, _, _ in parts}) == 33
        np.testing.assert_allclose(np.linalg.norm([q for _, _, q in parts], axis=1), 1)
        for name, lane in zip(crossing.NAMES, crossing.LANES):
            soles = [
                pos[2] - 0.085 * lane[-1]
                for body, pos, _ in parts
                if body.startswith(name + "_") and body.endswith("_shoe")
            ]
            assert len(soles) == 2
            assert min(soles) == pytest.approx(0, abs=1e-8)
            assert max(soles) <= 0.09


def test_collision_and_ray_labels_follow_the_same_actors(crossing, tmp_path):
    src, dst = tmp_path / "static.xml", tmp_path / "moving.xml"
    src.write_text('<mujoco><worldbody><body name="pelvis"/></worldbody></mujoco>')
    crossing.compose(src, dst)
    world = ET.parse(dst).find("worldbody")
    assert world[-1].get("name") == "pelvis"
    expected = [part for part, _, _ in crossing.frames(0, None)]
    assert [b.get("name") for b in world[:-1]] == expected
    for body in world[:-1]:
        assert body.get("mocap") == "true"
        assert body.find("geom[@group='0']") is not None
        for geom in body.findall("geom"):
            assert (
                (geom.get("group") == "0")
                == (geom.get("contype") == "1")
                == (geom.get("conaffinity") == "1")
            )
    with pytest.raises(ValueError):
        crossing.compose(dst, tmp_path / "duplicate.xml")


def test_nav2_crossing_uses_live_local_obstacles_and_nested_zones():
    base = yaml.safe_load((LAB / "navstart/nav2_lab.yaml").read_text())
    patch = yaml.safe_load((LAB / "pedestrians/nav2.yaml").read_text())
    assert "local_costmap" not in patch
    local = base["local_costmap"]["local_costmap"]["ros__parameters"]
    assert "obstacle_layer" in local["plugins"]
    assert local["obstacle_layer"]["scan"]["topic"] == "/scan"
    monitor = patch["collision_monitor"]["ros__parameters"]
    stop, slow = [
        np.array(monitor[k]["points"]).reshape(-1, 2)
        for k in ("PolygonStop", "PolygonSlow")
    ]
    assert stop[:, 0].max() < slow[:, 0].max()
    assert abs(stop[:, 1]).max() < abs(slow[:, 1]).max()
