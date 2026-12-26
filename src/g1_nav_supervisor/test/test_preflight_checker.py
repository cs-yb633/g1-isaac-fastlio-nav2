"""Regression checks for the project map format, named waypoints and V2 safety settings."""

import math
from pathlib import Path

import pytest
import yaml

from g1_nav_supervisor.preflight_checker import check_offline


V2 = Path(__file__).resolve().parents[2] / "g1_nav_bringup/config/nav2_mppi_stvl_params.yaml"


@pytest.fixture
def files(tmp_path):
    (tmp_path / "grid").mkdir()
    # Bottom row: free, unknown, occupied. First byte is a valid whitespace pixel.
    (tmp_path / "grid/test.pgm").write_bytes(b"P5\n# grid\n3 2\n255\n\n\xfe\x00\xfe\xcd\x00")
    grid = tmp_path / "map.yaml"
    grid.write_text(yaml.safe_dump(dict(
        image="grid/test.pgm", mode="trinary", resolution=0.5, origin=[-1, -2, 0],
        negate=0, free_thresh=0.196, occupied_thresh=0.65,
    )))
    pcd = tmp_path / "map_3d.pcd"
    pcd.write_text("FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 1\nDATA ascii\n0 0 0\n")
    waypoints = tmp_path / "default.yaml"
    waypoints.write_text("waypoints:\n  dock: {frame_id: map, x: -0.75, y: -1.75, yaw: 0}\n")
    params = tmp_path / "nav2.yaml"
    params.write_bytes(V2.read_bytes())
    return grid, pcd, waypoints, params


def failures(files):
    return {r["name"]: r["detail"] for r in check_offline(*files) if not r["ok"]}


def test_project_trinary_pgm_and_real_v2_parameters(files):
    assert not failures(files)
    report = check_offline(*files)
    assert {r["name"] for r in report} == {"map", "pcd", "waypoints", "waypoint.dock", "nav2"}
    assert all(set(r) == {"name", "ok", "detail"} for r in report)


def test_all_non_free_waypoints_are_reported(files):
    files[2].write_text("""waypoints:
  dock: {x: -1, y: -2, yaw: 0}
  wall: {x: 0.1, y: -1.75, yaw: 0}
  unobserved: {x: -0.4, y: -1.75, yaw: 0}
  left: {x: -1.001, y: -1.75, yaw: 0}
  right: {x: 0.5, y: -1.75, yaw: 0}
  top: {x: -0.75, y: -1, yaw: 0}
  down: {x: -0.75, y: -2.01, yaw: 0}
  other: {x: -0.75, y: -1.75, yaw: 0, frame_id: odom}
  nan: {x: -0.75, y: -1.75, yaw: .nan}
  missing: {x: -0.75, y: -1.75}
""")
    errors = failures(files)
    assert "waypoint.dock" not in errors
    assert "occupied" in errors["waypoint.wall"]
    assert "unknown" in errors["waypoint.unobserved"]
    for name in ("left", "right", "top", "down"):
        assert "outside map" in errors[f"waypoint.{name}"]
    assert "frame_id" in errors["waypoint.other"]
    assert "finite" in errors["waypoint.nan"]
    assert "yaw" in errors["waypoint.missing"]


def test_rotated_negated_ascii_grid(files):
    grid, _, points, _ = files
    meta = yaml.safe_load(grid.read_text())
    meta.update(origin=[0, 0, math.pi / 2], negate=1)
    grid.write_text(yaml.safe_dump(meta))
    (grid.parent / meta["image"]).write_text("P2\n2 1\n255\n# sample\n0 255\n")
    points.write_text("""waypoints:
  free: {x: -0.25, y: 0.25, yaw: 0}
  blocked: {x: -0.25, y: 0.75, yaw: 0}
""")
    assert failures(files) == {"waypoint.blocked": "cell (1, 0) occupied"}


def test_missing_and_invalid_inputs_do_not_mask_each_other(files):
    grid, pcd, waypoints, params = files
    pgm = grid.parent / "grid/test.pgm"
    pgm.write_bytes(b"P5\n3 2\n255\n\x00")
    pcd.write_bytes(b"")
    waypoints.write_text("waypoints: {}")
    params.write_text("invalid: [")
    assert set(failures(files)) == {"map", "pcd", "waypoints", "nav2"}
    pgm.unlink()
    assert "test.pgm" in failures(files)["map"]
    for path in files:
        path.unlink()
    assert set(failures(files)) == {"map", "pcd", "waypoints", "nav2"}


@pytest.mark.parametrize(("key", "value"), [
    ("origin", [0, 0]), ("resolution", 0), ("occupied_thresh", 0.1),
    ("free_thresh", math.inf), ("negate", 2), ("mode", "raw"),
])
def test_invalid_grid_metadata(files, key, value):
    meta = yaml.safe_load(files[0].read_text())
    meta[key] = value
    files[0].write_text(yaml.safe_dump(meta))
    assert "map" in failures(files)


@pytest.mark.parametrize(("key", "value"), [
    ("collision_monitor.cmd_vel_out_topic", "/wrong"),
    ("collision_monitor.source_timeout", 0.9),
    ("collision_monitor.scan.topic", "/scan_raw"),
    ("collision_monitor.observation_sources", "scan_raw"),
    ("collision_monitor.PolygonStop.action_type", "slowdown"),
    ("collision_monitor.PolygonStop.points", [0.5, 0.3, 0.5, -0.3, -0.5, -0.3, -0.5, 0.3]),
    ("collision_monitor.PolygonSlow.slowdown_ratio", 1),
    ("local_costmap.local_costmap.stvl_layer.enabled", False),
    ("controller_server.FollowPath.CostCritic.consider_footprint", False),
    ("controller_server.FollowPath.vy_max", 1.0),
    ("planner_server.GridBased.allow_unknown", True),
    ("velocity_smoother.max_velocity", [1.0, 1.0, 1.0]),
])
def test_v2_safety_regressions(files, key, value):
    config = yaml.safe_load(V2.read_text())
    section, *path = key.split(".")
    target = config[section]
    if section == "local_costmap":
        target = target[path.pop(0)]
    target = target["ros__parameters"]
    for component in path[:-1]:
        target = target[component]
    target[path[-1]] = value
    files[3].write_text(yaml.safe_dump(config))
    assert set(failures(files)) == {"nav2"}
