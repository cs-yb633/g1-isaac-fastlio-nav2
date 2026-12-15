"""Convert a 3D FAST-LIO2 PCD point cloud into a clean Nav2 2D occupancy map (.pgm/.yaml)."""

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Tuple

import numpy as np
import yaml


@dataclass(frozen=True)
class PcdToMapConfig:
    resolution: float = 0.05
    min_z_above_floor: float = 0.18
    max_z_above_floor: float = 1.55
    floor_band_m: float = 0.12
    min_points_per_cell: int = 2
    padding_m: float = 0.50
    remove_isolated_cells: bool = True


def project_pcd_to_occupancy(
    points_xyz: np.ndarray,
    config: PcdToMapConfig = PcdToMapConfig(),
) -> Tuple[np.ndarray, Dict[str, object]]:
    """Project 3D XYZ map points to a clean Nav2 PGM grid (254=free, 205=unknown, 0=occupied)."""
    pts = np.asarray(points_xyz, dtype=np.float64).reshape(-1, 3)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) < 10:
        raise ValueError("PCD contains too few valid points to generate a 2D map")

    # Robust floor height estimation from 5th percentile Z
    z_floor = float(np.percentile(pts[:, 2], 5.0))
    z_rel = pts[:, 2] - z_floor

    obs_mask = (z_rel >= config.min_z_above_floor) & (z_rel <= config.max_z_above_floor)
    floor_mask = np.abs(z_rel) <= config.floor_band_m
    obs_pts = pts[obs_mask]
    floor_pts = pts[floor_mask]
    if len(obs_pts) == 0:
        raise ValueError("No obstacle points found within [min_z_above_floor, max_z_above_floor]")

    res = float(config.resolution)
    min_x = float(np.min(pts[:, 0])) - config.padding_m
    max_x = float(np.max(pts[:, 0])) + config.padding_m
    min_y = float(np.min(pts[:, 1])) - config.padding_m
    max_y = float(np.max(pts[:, 1])) + config.padding_m

    width = int(np.ceil((max_x - min_x) / res)) + 1
    height = int(np.ceil((max_y - min_y) / res)) + 1

    # Start all unknown (205)
    grid = np.full((height, width), 205, dtype=np.uint8)

    # Mark observed floor points as free (254)
    if len(floor_pts) > 0:
        fx = np.clip(((floor_pts[:, 0] - min_x) / res).astype(np.int32), 0, width - 1)
        fy = np.clip(((floor_pts[:, 1] - min_y) / res).astype(np.int32), 0, height - 1)
        grid[fy, fx] = 254

    # Count obstacle hits per cell to filter single-point dust/pedestrians
    ox = np.clip(((obs_pts[:, 0] - min_x) / res).astype(np.int32), 0, width - 1)
    oy = np.clip(((obs_pts[:, 1] - min_y) / res).astype(np.int32), 0, height - 1)
    counts = np.zeros((height, width), dtype=np.int32)
    np.add.at(counts, (oy, ox), 1)
    occupied = counts >= int(config.min_points_per_cell)

    if config.remove_isolated_cells and height >= 3 and width >= 3:
        # Keep occupied cells that have at least 1 occupied 8-neighbor
        padded = np.pad(occupied.astype(np.uint8), 1, mode="constant")
        nbr_sum = (
            padded[:-2, :-2] + padded[:-2, 1:-1] + padded[:-2, 2:] +
            padded[1:-1, :-2] + padded[1:-1, 2:] +
            padded[2:, :-2] + padded[2:, 1:-1] + padded[2:, 2:]
        )
        occupied = occupied & (nbr_sum >= 1)

    grid[occupied] = 0

    # Flip Y for standard PGM top-to-bottom image convention
    pgm_grid = np.flipud(grid)
    metadata = {
        "resolution": res,
        "origin": [round(min_x, 4), round(min_y, 4), 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.196,
        "estimated_floor_z_m": round(z_floor, 4),
        "occupied_cells": int(np.sum(occupied)),
        "width": width,
        "height": height,
    }
    return pgm_grid, metadata


def write_nav2_map(output_dir: Path, pgm_grid: np.ndarray, metadata: Dict[str, object], map_stem: str = "map") -> Tuple[Path, Path]:
    """Write standard Nav2 map.pgm (binary P5) and map.yaml."""
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    pgm_path = out / f"{map_stem}.pgm"
    yaml_path = out / f"{map_stem}.yaml"

    h, w = pgm_grid.shape
    header = f"P5\n{w} {h}\n255\n".encode("ascii")
    pgm_path.write_bytes(header + pgm_grid.astype(np.uint8).tobytes())

    nav2_yaml = {
        "image": pgm_path.name,
        "mode": "trinary",
        "resolution": float(metadata["resolution"]),
        "origin": list(metadata["origin"]),
        "negate": int(metadata["negate"]),
        "occupied_thresh": float(metadata["occupied_thresh"]),
        "free_thresh": float(metadata["free_thresh"]),
    }
    yaml_path.write_text(yaml.safe_dump(nav2_yaml, sort_keys=False), encoding="utf-8")
    return yaml_path, pgm_path
