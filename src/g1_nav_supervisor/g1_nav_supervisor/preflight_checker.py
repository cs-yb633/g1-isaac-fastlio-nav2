"""Read-only checks for the G1 V2 map, waypoint store and Nav2 parameters."""

from dataclasses import dataclass
import math
from pathlib import Path
import re

import yaml

from .pcd_validation import MAX_ABS_POSITION_M, validate_pcd


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _number(value):
    _require(type(value) in (float, int) and math.isfinite(value), "expected finite number")
    return value


class _ConfigLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        mapping = super().construct_mapping(node, deep)
        _require(len(mapping) == len(node.value), "duplicate YAML key")
        return mapping


def _yaml(path):
    path = Path(path)
    _require(path.is_file(), f"YAML file missing: {path}")
    data = yaml.load(path.read_text(encoding="utf-8"), Loader=_ConfigLoader)
    _require(isinstance(data, dict), f"{path} must contain a YAML mapping")
    return data


def _pgm(path):
    """Read P5 (project writer) or P2 (ASCII). Never strip bytes from the P5 raster."""
    _require(path.is_file(), f"PGM file missing: {path}")
    raw = path.read_bytes()
    header = re.match(
        rb"(P[25])(?:\s|#[^\n]*\n)+(\d+)(?:\s|#[^\n]*\n)+(\d+)"
        rb"(?:\s|#[^\n]*\n)+(\d+)(?:\r\n|\s)", raw,
    )
    _require(header, f"invalid PGM header in {path}")
    width, height, maximum = map(int, header.group(2, 3, 4))
    _require(width > 0 and height > 0 and 0 < maximum <= 255, "expected an 8-bit PGM")
    pixels = raw[header.end():]
    if header[1] == b"P2":
        samples = re.sub(rb"#[^\n]*", b"", pixels).split()
        _require(all(s.isdigit() for s in samples), "invalid ASCII PGM sample")
        pixels = bytes(map(int, samples))
    _require(len(pixels) == width * height, "PGM raster length mismatch")
    _require(maximum == 255 or max(pixels) <= maximum, "PGM sample above maximum")
    return width, height, maximum, pixels


@dataclass(frozen=True)
class _Grid:
    width: int
    height: int
    maximum: int
    pixels: bytes
    origin: tuple
    resolution: float
    negate: int
    free: float
    occupied: float

    def check_pose(self, pose):
        _require(isinstance(pose, dict), "expected x, y and yaw")
        _require(pose.get("frame_id", "map") == "map", "expected frame_id map")
        x, y, _ = (_number(pose[key]) for key in ("x", "y", "yaw"))
        ox, oy, yaw = self.origin
        # Invert the map origin transform. PGM row zero is the top of the map.
        c, s = math.cos(yaw), math.sin(yaw)
        i = math.floor((c * (x - ox) + s * (y - oy)) / self.resolution)
        j = math.floor((-s * (x - ox) + c * (y - oy)) / self.resolution)
        cell = f"cell ({i}, {j})"
        _require(0 <= i < self.width and 0 <= j < self.height, f"{cell} outside map")
        pixel = self.pixels[(self.height - 1 - j) * self.width + i]
        probability = (pixel if self.negate else self.maximum - pixel) / self.maximum
        _require(probability <= self.occupied, f"{cell} occupied")
        _require(probability < self.free, f"{cell} unknown")
        return f"{cell} free"


def _load_map(path):
    data = _yaml(path)
    _require(data.get("mode", "trinary") == "trinary", "expected a trinary map")
    origin = data["origin"]
    _require(isinstance(origin, list) and len(origin) == 3, "expected origin [x, y, yaw]")
    resolution = _number(data["resolution"])
    _require(2 ** -126 <= resolution <= MAX_ABS_POSITION_M, "invalid float32 map resolution")
    free, occupied = _number(data["free_thresh"]), _number(data["occupied_thresh"])
    _require(0 <= free < occupied <= 1, "invalid occupancy thresholds")
    _require(type(data["negate"]) is int and data["negate"] in (0, 1), "negate must be 0 or 1")
    _require(isinstance(data["image"], str) and data["image"].strip(), "invalid map image")
    image = Path(path).parent / data["image"]
    origin = tuple(map(_number, origin))
    raster = _pgm(image)
    _require(max(map(abs, origin[:2])) <= MAX_ABS_POSITION_M
             and max(raster[:2]) * resolution <= 2 * MAX_ABS_POSITION_M,
             "map origin or extent outside the navigation envelope")
    return _Grid(*raster, origin, resolution, data["negate"], free, occupied)


def _check_pcd(path):
    path = Path(path)
    _require(path.is_file(), f"PCD file missing: {path}")
    return validate_pcd(path)


def _listed(names, name):
    return isinstance(names, list) and name in names


def _rectangle(cm, name, action):
    """Check the V2 axis-aligned rectangles, including winding around all four corners."""
    zone = cm[name]
    _require(_listed(cm["polygons"], name) and zone.get("enabled", True) is True
             and zone["action_type"] == action and zone["type"] == "polygon"
             and type(zone["max_points"]) is int and 0 <= zone["max_points"] <= 1,
             f"invalid or disabled {name} {action} zone")
    points = list(map(_number, zone["points"]))
    xs, ys = points[::2], points[1::2]
    _require(len(points) == 8 and len(set(xs)) == len(set(ys)) == 2
             and len(set(zip(xs, ys))) == 4
             and all(xs[i] == xs[i-1] or ys[i] == ys[i-1] for i in range(4)),
             f"invalid {name} rectangle")
    return -min(xs), max(xs), -min(ys), max(ys)


OBSTACLE_TOPICS = {
    "mid360_3d_obstacles": "/g1/obstacle_cloud",
    "fused_obstacles": "/g1/fused_obstacle_cloud",
}


def obstacle_topics(config):
    """Validate only the active STVL sources, including every source in a mixed list."""
    local = config["local_costmap"]["local_costmap"]["ros__parameters"]
    layer = local["stvl_layer"]
    _require(_listed(local["plugins"], "stvl_layer") and layer["enabled"] is True
             and layer["plugin"] == "spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer",
             "STVL layer missing or disabled")
    names = layer.get("observation_sources")
    _require(isinstance(names, str) and names.strip(), "missing STVL observation_sources")
    topics = []
    for name in names.split():
        source = layer.get(name)
        _require(name in OBSTACLE_TOPICS and isinstance(source, dict)
                 and source.get("topic") == OBSTACLE_TOPICS[name]
                 and source.get("data_type") == "PointCloud2"
                 and source.get("enabled", True) is True and source.get("marking") is True,
                 f"invalid STVL obstacle marking source: {name}")
        topics.append(source["topic"])
    _require(len(topics) == len(set(topics)), "duplicate STVL source")
    return tuple(topics)


def _check_nav2(path):
    config = _yaml(path)
    cm = config["collision_monitor"]["ros__parameters"]
    _require(cm.get("enabled", True) is True and cm["base_frame_id"] == "base_footprint"
             and cm["cmd_vel_in_topic"] == "/cmd_vel_smoothed"
             and cm["cmd_vel_out_topic"] == "/cmd_vel", "collision_monitor velocity chain")
    _require(_listed(cm["observation_sources"], "scan") and cm["scan"]["type"] == "scan"
             and cm["scan"].get("enabled", True) is True and cm["scan"]["topic"] == "/scan"
             and 0 < _number(cm["source_timeout"]) <= 0.35, "collision_monitor scan/timeout")
    stop = _rectangle(cm, "PolygonStop", "stop")
    slow = _rectangle(cm, "PolygonSlow", "slowdown")
    _require(all(math.hypot(0.24, 0.30) < a < b for a, b in zip(stop, slow))
             and 0 < _number(cm["PolygonSlow"]["slowdown_ratio"]) < 1,
             "stop/slowdown zones must cover the rotating G1 footprint")

    obstacle_topics(config)
    planner = config["planner_server"]["ros__parameters"]
    _require(_listed(planner["planner_plugins"], "GridBased")
             and planner["GridBased"]["allow_unknown"] is False,
             "GridBased planner missing or allows unknown cells")
    controller = config["controller_server"]["ros__parameters"]
    mppi = controller["FollowPath"]
    _require(_listed(controller["controller_plugins"], "FollowPath")
             and mppi["plugin"] == "nav2_mppi_controller::MPPIController"
             and _listed(mppi["critics"], "CostCritic")
             and mppi["CostCritic"]["enabled"] is True
             and mppi["CostCritic"]["consider_footprint"] is True, "MPPI footprint checking")
    smoother = config["velocity_smoother"]["ros__parameters"]
    _require(0 < _number(smoother["velocity_timeout"]) <= 0.5, "velocity_smoother timeout")
    upper = list(map(_number, smoother["max_velocity"]))
    lower = list(map(_number, smoother["min_velocity"]))
    _require(len(upper) == len(lower) == 3 and -0.15 <= lower[0] <= _number(mppi["vx_min"]) <= 0
             and all(0 <= _number(mppi[key]) <= limit <= maximum and -maximum <= minimum <= 0
                     for key, limit, minimum, maximum in zip(
                         ("vx_max", "vy_max", "wz_max"), upper, lower, (0.35, 0.14, 0.55))),
             "velocity limits outside the V2 envelope")
    return "V2 collision monitor, STVL, planner, MPPI and velocity smoother"


def check_offline(map_yaml, pcd, waypoints, params) -> list[dict]:
    """Return independent blocking results, including a result for each named waypoint."""
    checks = []

    def run(name, check, *args):
        try:
            result = check(*args)
        except (OSError, ValueError, TypeError, KeyError, AttributeError,
                OverflowError, RecursionError, yaml.YAMLError) as exc:
            checks.append(dict(name=name, ok=False, detail=str(exc)))
            return None
        detail = result if isinstance(result, str) else str(args[0])
        checks.append(dict(name=name, ok=True, detail=detail))
        return result

    grid = run("map", _load_map, map_yaml)
    run("pcd", _check_pcd, pcd)
    run("nav2", _check_nav2, params)

    def load_waypoints(path):
        entries = _yaml(path)["waypoints"]
        _require(isinstance(entries, dict) and entries, "expected a non-empty waypoints mapping")
        _require(all(str(name).strip() for name in entries), "empty waypoint name")
        return entries

    entries = run("waypoints", load_waypoints, waypoints)
    if grid and entries:
        for name, pose in entries.items():
            run(f"waypoint.{name}", grid.check_pose, pose)
    return checks
