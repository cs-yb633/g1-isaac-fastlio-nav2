"""Fast 3D obstacle cloud filtering (ground/ceiling/self-body removal) for Nav2 STVL."""

from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class GroundFilterConfig:
    min_z: float = 0.14
    max_z: float = 1.65
    min_range: float = 0.36
    max_range: float = 12.0
    self_box_x_min: float = -0.32
    self_box_x_max: float = 0.32
    self_box_y_min: float = -0.38
    self_box_y_max: float = 0.38
    voxel_size: float = 0.06


def filter_obstacle_cloud_xyz(
    points_xyz: np.ndarray,
    config: GroundFilterConfig,
    *,
    sensor_height_m: float = 0.0,
    invert_roll_pi: bool = False,
    pitch_rad: float = 0.0,
) -> np.ndarray:
    """Transform sensor cloud into upright base_footprint height frame and strip floor/self-hits."""
    pts = np.asarray(points_xyz, dtype=np.float32).reshape(-1, 3)
    if len(pts) == 0:
        return pts

    # Apply optional sensor-to-upright-base rotation + height offset
    work = pts.astype(np.float64, copy=True)
    if pitch_rad != 0.0:
        cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
        x_new = cp * work[:, 0] + sp * work[:, 2]
        z_new = -sp * work[:, 0] + cp * work[:, 2]
        work[:, 0] = x_new
        work[:, 2] = z_new
    if invert_roll_pi:
        work[:, 1] = -work[:, 1]
        work[:, 2] = -work[:, 2]
    work[:, 2] += float(sensor_height_m)

    # Filter ground, ceiling, distance, and G1 self-body envelope
    x, y, z = work[:, 0], work[:, 1], work[:, 2]
    r2 = x * x + y * y
    in_self_box = (
        (x >= config.self_box_x_min) & (x <= config.self_box_x_max) &
        (y >= config.self_box_y_min) & (y <= config.self_box_y_max)
    )
    keep = (
        (z >= config.min_z) & (z <= config.max_z) &
        (r2 >= config.min_range * config.min_range) &
        (r2 <= config.max_range * config.max_range) &
        (~in_self_box)
    )
    filtered = work[keep].astype(np.float32)
    if len(filtered) == 0 or config.voxel_size <= 0.0:
        return filtered
    keys = np.floor(filtered / float(config.voxel_size)).astype(np.int64)
    _, unique_idx = np.unique(keys, axis=0, return_index=True)
    return filtered[unique_idx]
