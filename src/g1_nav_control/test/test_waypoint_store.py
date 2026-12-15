"""Unit tests for waypoint YAML storage, yaw/quaternion math, and CLI commands."""

import json
import math

import pytest

from g1_nav_control import g1_waypoint_nav
from g1_nav_control.waypoint_store import (
    Waypoint,
    load_waypoints,
    quaternion_to_yaw,
    save_waypoints,
    yaw_to_quaternion,
)


@pytest.mark.parametrize("yaw", [0.0, 0.5, -1.2, math.pi - 1e-4, -math.pi + 1e-4])
def test_yaw_quaternion_roundtrip(yaw):
    qx, qy, qz, qw = yaw_to_quaternion(yaw)
    assert qx == 0.0 and qy == 0.0
    assert quaternion_to_yaw(qx, qy, qz, qw) == pytest.approx(yaw, abs=1e-9)


def test_save_load_and_cli_management(tmp_path, capsys):
    wp_file = tmp_path / "lab.yaml"
    assert load_waypoints(wp_file) == {}

    rc = g1_waypoint_nav.main(
        ["save", "dock", "--file", str(wp_file), "--x", "1.25", "--y", "-0.5", "--yaw", "1.57"]
    )
    assert rc == 0
    capsys.readouterr()

    rc = g1_waypoint_nav.main(["list", "--file", str(wp_file)])
    assert rc == 0
    listed = json.loads(capsys.readouterr().out)
    assert "dock" in listed
    assert listed["dock"]["x"] == pytest.approx(1.25)
    assert listed["dock"]["y"] == pytest.approx(-0.5)

    rc = g1_waypoint_nav.main(["delete", "dock", "--file", str(wp_file)])
    assert rc == 0
    assert load_waypoints(wp_file) == {}

    # Deleting missing waypoint returns error code 2
    rc = g1_waypoint_nav.main(["delete", "nonexistent", "--file", str(wp_file)])
    assert rc == 2


def test_save_waypoints_rejects_nonfinite():
    with pytest.raises(ValueError):
        Waypoint("bad", math.nan, 0.0, 0.0)
