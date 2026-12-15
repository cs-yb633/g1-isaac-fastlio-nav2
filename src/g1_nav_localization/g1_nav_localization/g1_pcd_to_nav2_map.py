"""CLI tool converting a 3D FAST-LIO2 PCD map into a raycasted Nav2 2D occupancy grid."""

import argparse
import csv
import json
from pathlib import Path
import sys
from typing import List, Tuple

from .pcd_io import load_pcd_xyz
from .pcd_map_logic import PcdToMapConfig, project_pcd_to_occupancy, write_nav2_map


def _load_trajectory_csv(path: Path) -> List[Tuple[float, float]]:
    pts: List[Tuple[float, float]] = []
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            x_key = "x" if "x" in row else "position_x"
            y_key = "y" if "y" in row else "position_y"
            pts.append((float(row[x_key]), float(row[y_key])))
    return pts


def main(args=None) -> int:
    parser = argparse.ArgumentParser(
        description="Project a FAST-LIO2 3D PCD map into a raycasted Nav2 2D occupancy grid."
    )
    parser.add_argument("--pcd", required=True, help="Input 3D .pcd file path")
    parser.add_argument("--output-dir", required=True, help="Output directory for map.yaml & map.pgm")
    parser.add_argument("--map-stem", default="map", help="Base filename (default: map)")
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument("--min-z", type=float, default=0.18, help="Min obstacle height above floor (m)")
    parser.add_argument("--max-z", type=float, default=1.55, help="Max obstacle height above floor (m)")
    parser.add_argument("--min-points", type=int, default=2, help="Min points per cell to mark occupied")
    parser.add_argument("--trajectory", default=None, help="Optional CSV with x,y viewpoints for raycasting")
    parser.add_argument("--no-raycast", action="store_true", help="Disable free-space raycasting")
    opts = parser.parse_args(args)

    try:
        pts = load_pcd_xyz(Path(opts.pcd))
        viewpoints = _load_trajectory_csv(Path(opts.trajectory)) if opts.trajectory else None
        cfg = PcdToMapConfig(
            resolution=opts.resolution,
            min_z_above_floor=opts.min_z,
            max_z_above_floor=opts.max_z,
            min_points_per_cell=opts.min_points,
            enable_free_space_raycasting=not opts.no_raycast,
        )
        pgm, meta = project_pcd_to_occupancy(pts, cfg, viewpoints_xy=viewpoints)
        yaml_path, pgm_path = write_nav2_map(Path(opts.output_dir), pgm, meta, map_stem=opts.map_stem)
        meta["yaml_path"] = str(yaml_path)
        meta["pgm_path"] = str(pgm_path)
        meta["input_points"] = int(len(pts))
        print(json.dumps(meta, indent=2))
        return 0
    except Exception as error:  # noqa: BLE001
        print(f"ERROR: {error}", file=sys.stderr)
        return 2
