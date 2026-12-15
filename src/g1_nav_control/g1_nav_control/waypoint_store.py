"""Pure YAML waypoint storage and planar SE(2) pose helpers."""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, Tuple

import yaml


@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    yaw: float
    frame_id: str = "map"

    def __post_init__(self):
        if not self.name or not self.name.strip():
            raise ValueError("waypoint name must not be empty")
        if not (math.isfinite(self.x) and math.isfinite(self.y) and math.isfinite(self.yaw)):
            raise ValueError("waypoint coordinates must be finite")


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Return planar (x, y, z, w) quaternion for a yaw rotation around +Z."""
    half = float(yaw) / 2.0
    return (0.0, 0.0, math.sin(half), math.cos(half))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract yaw in radians from quaternion (x, y, z, w)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def load_waypoints(path: Path) -> Dict[str, Waypoint]:
    path = Path(path)
    if not path.exists():
        return {}
    raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    entries = raw.get("waypoints", {})
    if not isinstance(entries, dict):
        raise ValueError(f"Invalid waypoints YAML in {path}: expected mapping under 'waypoints'")
    result: Dict[str, Waypoint] = {}
    for name, data in entries.items():
        result[str(name)] = Waypoint(
            name=str(name),
            x=float(data["x"]),
            y=float(data["y"]),
            yaw=float(data["yaw"]),
            frame_id=str(data.get("frame_id", "map")),
        )
    return result


def save_waypoints(path: Path, waypoints: Dict[str, Waypoint]) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "waypoints": {
            name: {
                "frame_id": wp.frame_id,
                "x": round(wp.x, 4),
                "y": round(wp.y, 4),
                "yaw": round(wp.yaw, 4),
            }
            for name, wp in sorted(waypoints.items())
        }
    }
    path.write_text(yaml.safe_dump(payload, sort_keys=False), encoding="utf-8")
