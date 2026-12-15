"""Convert a 3D FAST-LIO2 PCD map into a clean Nav2 2D occupancy map with Free-Space Raycasting."""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple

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
    enable_free_space_raycasting: bool = True
    raycast_num_angles: int = 720
    max_raycast_range_m: float = 8.0
    viewpoint_spacing_m: float = 0.60


def _sample_floor_viewpoints(
    floor_mask: np.ndarray,
    occupied: np.ndarray,
    spacing_cells: int,
    clearance_cells: int = 3,
) -> np.ndarray:
    """Infer clean interior viewpoints from observed floor cells spaced evenly apart."""
    h, w = floor_mask.shape
    if not np.any(floor_mask):
        return np.zeros((0, 2), dtype=np.int32)

    # Reject floor cells immediately adjacent to occupied walls
    if clearance_cells > 0:
        occ_pad = np.pad(occupied.astype(np.uint8), clearance_cells, mode="constant")
        near_occ = np.zeros_like(occupied, dtype=bool)
        for dy in range(-clearance_cells, clearance_cells + 1):
            for dx in range(-clearance_cells, clearance_cells + 1):
                y0 = clearance_cells + dy
                x0 = clearance_cells + dx
                near_occ |= occ_pad[y0:y0 + h, x0:x0 + w].astype(bool)
        safe_floor = floor_mask & (~near_occ)
    else:
        safe_floor = floor_mask

    ys, xs = np.nonzero(safe_floor)
    if len(xs) == 0:
        ys, xs = np.nonzero(floor_mask)
    if len(xs) == 0:
        return np.zeros((0, 2), dtype=np.int32)

    # Spatial bucket subsample so viewpoints are spaced by ~spacing_cells
    step = max(1, int(spacing_cells))
    buckets = np.column_stack([xs // step, ys // step])
    _, unique_idx = np.unique(buckets, axis=0, return_index=True)
    return np.column_stack([xs[unique_idx], ys[unique_idx]]).astype(np.int32)


def _raycast_free_space(
    occupied: np.ndarray,
    viewpoints_ij: np.ndarray,
    *,
    num_angles: int,
    max_range_cells: int,
) -> np.ndarray:
    """Cast 2D visibility rays from viewpoints to occupied walls; never penetrates walls.

    Only rays that terminate on an occupied wall (within max_range_cells) clear their
    interior line-of-sight cells as Free, preserving unvisited space behind walls and
    outside open boundaries as Unknown (205).
    """
    h, w = occupied.shape
    free = np.zeros((h, w), dtype=bool)
    if len(viewpoints_ij) == 0 or max_range_cells <= 1:
        return free

    angles = np.linspace(0.0, 2.0 * math.pi, int(num_angles), endpoint=False)
    cos_a = np.cos(angles)
    sin_a = np.sin(angles)
    steps = np.arange(0, int(max_range_cells) + 1, 0.5, dtype=np.float64)

    # Precompute integer ray offsets for all angles: shape (num_angles, max_range_cells + 1)
    dx_mat = np.rint(cos_a[:, None] * steps[None, :]).astype(np.int32)
    dy_mat = np.rint(sin_a[:, None] * steps[None, :]).astype(np.int32)

    for vx, vy in viewpoints_ij:
        rx = vx + dx_mat
        ry = vy + dy_mat
        in_bounds = (rx >= 0) & (rx < w) & (ry >= 0) & (ry < h)
        rx_c = np.clip(rx, 0, w - 1)
        ry_c = np.clip(ry, 0, h - 1)
        hit_mat = in_bounds & occupied[ry_c, rx_c]
        has_hit = np.any(hit_mat, axis=1)
        if not np.any(has_hit):
            continue
        first_hit = np.argmax(hit_mat[has_hit], axis=1)
        # Clear all cells strictly before the first wall hit on each hitting ray
        rx_h = rx_c[has_hit]
        ry_h = ry_c[has_hit]
        for row_i, hit_step in enumerate(first_hit):
            if hit_step > 0:
                free[ry_h[row_i, :hit_step], rx_h[row_i, :hit_step]] = True

    free[occupied] = False
    return free


def _close_interior_free_holes(free: np.ndarray, occupied: np.ndarray) -> np.ndarray:
    """Fill isolated Unknown pixels surrounded by >=5 Free neighbors and 0 Occupied neighbors."""
    h, w = free.shape
    if h < 3 or w < 3:
        return free
    f_pad = np.pad(free.astype(np.uint8), 1, mode="constant")
    o_pad = np.pad(occupied.astype(np.uint8), 1, mode="constant")
    f_nbr = (
        f_pad[:-2, :-2] + f_pad[:-2, 1:-1] + f_pad[:-2, 2:] +
        f_pad[1:-1, :-2] + f_pad[1:-1, 2:] +
        f_pad[2:, :-2] + f_pad[2:, 1:-1] + f_pad[2:, 2:]
    )
    o_nbr = (
        o_pad[:-2, :-2] + o_pad[:-2, 1:-1] + o_pad[:-2, 2:] +
        o_pad[1:-1, :-2] + o_pad[1:-1, 2:] +
        o_pad[2:, :-2] + o_pad[2:, 1:-1] + o_pad[2:, 2:]
    )
    return free | ((~occupied) & (o_nbr == 0) & (f_nbr >= 5))


def project_pcd_to_occupancy(
    points_xyz: np.ndarray,
    config: PcdToMapConfig = PcdToMapConfig(),
    viewpoints_xy: Optional[Sequence[Tuple[float, float]]] = None,
) -> Tuple[np.ndarray, Dict[str, object]]:
    """Project 3D XYZ map points to a clean Nav2 PGM grid (254=free, 205=unknown, 0=occupied)."""
    pts = np.asarray(points_xyz, dtype=np.float64).reshape(-1, 3)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) < 10:
        raise ValueError("PCD contains too few valid points to generate a 2D map")

    # Robust floor height: lowest 5cm Z-bin with >=3 points (immune to single-point below-floor glitches
    # AND immune to rooms where vertical walls vastly outnumber floor points).
    z_vals = pts[:, 2]
    z_min, z_p05 = float(np.min(z_vals)), float(np.percentile(z_vals, 5.0))
    if (z_p05 - z_min) > 0.15:
        bins = np.floor((z_vals - z_min) / 0.05).astype(np.int64)
        uniq_bins, bin_counts = np.unique(bins, return_counts=True)
        valid_bins = uniq_bins[bin_counts >= 3]
        if len(valid_bins) > 0:
            low_bin = int(valid_bins[0])
            z_floor = float(np.median(z_vals[bins == low_bin]))
        else:
            z_floor = z_p05
    else:
        z_floor = z_p05
    z_rel = pts[:, 2] - z_floor

    obs_mask = (z_rel >= config.min_z_above_floor) & (z_rel <= config.max_z_above_floor)
    floor_mask_pts = np.abs(z_rel) <= config.floor_band_m
    obs_pts = pts[obs_mask]
    floor_pts = pts[floor_mask_pts]
    if len(obs_pts) == 0:
        raise ValueError("No obstacle points found within [min_z_above_floor, max_z_above_floor]")

    res = float(config.resolution)
    min_x = float(np.min(pts[:, 0])) - config.padding_m
    max_x = float(np.max(pts[:, 0])) + config.padding_m
    min_y = float(np.min(pts[:, 1])) - config.padding_m
    max_y = float(np.max(pts[:, 1])) + config.padding_m

    width = int(np.ceil((max_x - min_x) / res)) + 1
    height = int(np.ceil((max_y - min_y) / res)) + 1

    # 1. Occupied obstacle mask with minimum density & isolated-speckle removal
    ox = np.clip(((obs_pts[:, 0] - min_x) / res).astype(np.int32), 0, width - 1)
    oy = np.clip(((obs_pts[:, 1] - min_y) / res).astype(np.int32), 0, height - 1)
    counts = np.zeros((height, width), dtype=np.int32)
    np.add.at(counts, (oy, ox), 1)
    occupied = counts >= int(config.min_points_per_cell)

    if config.remove_isolated_cells and height >= 3 and width >= 3:
        padded = np.pad(occupied.astype(np.uint8), 1, mode="constant")
        nbr_sum = (
            padded[:-2, :-2] + padded[:-2, 1:-1] + padded[:-2, 2:] +
            padded[1:-1, :-2] + padded[1:-1, 2:] +
            padded[2:, :-2] + padded[2:, 1:-1] + padded[2:, 2:]
        )
        occupied = occupied & (nbr_sum >= 1)

    # 2. Observed floor cells
    floor_grid = np.zeros((height, width), dtype=bool)
    if len(floor_pts) > 0:
        fx = np.clip(((floor_pts[:, 0] - min_x) / res).astype(np.int32), 0, width - 1)
        fy = np.clip(((floor_pts[:, 1] - min_y) / res).astype(np.int32), 0, height - 1)
        floor_grid[fy, fx] = True
    floor_grid[occupied] = False

    free_grid = floor_grid.copy()
    raycast_vp_count = 0

    # 3. Free-Space Raycasting from explicit trajectory or inferred open-floor viewpoints
    if config.enable_free_space_raycasting:
        if viewpoints_xy is not None and len(viewpoints_xy) > 0:
            vp_arr = np.asarray(viewpoints_xy, dtype=np.float64).reshape(-1, 2)
            vpx = np.clip(((vp_arr[:, 0] - min_x) / res).astype(np.int32), 0, width - 1)
            vpy = np.clip(((vp_arr[:, 1] - min_y) / res).astype(np.int32), 0, height - 1)
            vp_ij = np.column_stack([vpx, vpy])
            # Drop any viewpoint that lands directly inside an occupied cell
            vp_ij = vp_ij[~occupied[vp_ij[:, 1], vp_ij[:, 0]]]
        else:
            spacing_cells = max(2, int(round(config.viewpoint_spacing_m / res)))
            vp_ij = _sample_floor_viewpoints(floor_grid, occupied, spacing_cells=spacing_cells)

        raycast_vp_count = int(len(vp_ij))
        if raycast_vp_count > 0:
            ray_free = _raycast_free_space(
                occupied,
                vp_ij,
                num_angles=config.raycast_num_angles,
                max_range_cells=int(round(config.max_raycast_range_m / res)),
            )
            free_grid |= ray_free
            free_grid = _close_interior_free_holes(free_grid, occupied)

    grid = np.full((height, width), 205, dtype=np.uint8)
    grid[free_grid] = 254
    grid[occupied] = 0

    pgm_grid = np.flipud(grid)
    metadata = {
        "resolution": res,
        "origin": [round(min_x, 4), round(min_y, 4), 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.196,
        "estimated_floor_z_m": round(z_floor, 4),
        "occupied_cells": int(np.sum(occupied)),
        "free_cells": int(np.sum(free_grid)),
        "raycast_viewpoints": raycast_vp_count,
        "width": width,
        "height": height,
    }
    return pgm_grid, metadata


def write_nav2_map(
    output_dir: Path, pgm_grid: np.ndarray, metadata: Dict[str, object], map_stem: str = "map"
) -> Tuple[Path, Path]:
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
