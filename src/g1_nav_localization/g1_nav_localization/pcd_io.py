"""Dependency-free ASCII and binary PCD reader/writer for XYZ point clouds."""

from pathlib import Path
import struct
from typing import Tuple

import numpy as np


def _dtype_for_field(field_type: str, size: int) -> str:
    mapping = {
        ("F", 4): "f4",
        ("F", 8): "f8",
        ("I", 1): "i1",
        ("I", 2): "i2",
        ("I", 4): "i4",
        ("U", 1): "u1",
        ("U", 2): "u2",
        ("U", 4): "u4",
    }
    if (field_type, size) not in mapping:
        raise ValueError(f"Unsupported PCD field type/size: {field_type}/{size}")
    return "<" + mapping[(field_type, size)]


def load_pcd_xyz(path: Path) -> np.ndarray:
    """Load an ASCII or binary PCD file and return finite float32 (N, 3) XYZ array."""
    raw = Path(path).read_bytes()
    header_lines = []
    offset = 0
    while offset < len(raw):
        nl = raw.find(b"\n", offset)
        if nl == -1:
            raise ValueError(f"Invalid PCD header in {path}")
        line = raw[offset:nl].decode("ascii", errors="ignore").strip()
        offset = nl + 1
        if not line or line.startswith("#"):
            continue
        header_lines.append(line)
        if line.startswith("DATA "):
            break

    meta = {}
    for line in header_lines:
        parts = line.split()
        meta[parts[0].upper()] = parts[1:]

    fields = meta.get("FIELDS", [])
    sizes = [int(s) for s in meta.get("SIZE", [])]
    types = meta.get("TYPE", [])
    counts = [int(c) for c in meta.get("COUNT", ["1"] * len(fields))]
    data_mode = (meta.get("DATA", [""])[0]).lower()
    points_count = int(meta.get("POINTS", ["0"])[0])

    if not {"x", "y", "z"}.issubset(set(fields)):
        raise ValueError(f"PCD {path} missing x/y/z fields: {fields}")
    if points_count == 0:
        return np.zeros((0, 3), dtype=np.float32)

    if data_mode == "ascii":
        ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")
        text = raw[offset:].decode("ascii", errors="ignore")
        rows = []
        for line in text.splitlines():
            line = line.strip()
            if not line:
                continue
            vals = line.split()
            if len(vals) > max(ix, iy, iz):
                rows.append((float(vals[ix]), float(vals[iy]), float(vals[iz])))
        pts = np.asarray(rows, dtype=np.float32)
    elif data_mode == "binary":
        dtype_fields = []
        for fname, ftype, fsize, fcount in zip(fields, types, sizes, counts):
            dt = _dtype_for_field(ftype, fsize)
            if fcount == 1:
                dtype_fields.append((fname, dt))
            else:
                dtype_fields.append((fname, dt, (fcount,)))
        struct_dt = np.dtype(dtype_fields)
        n_avail = (len(raw) - offset) // struct_dt.itemsize
        n_read = min(points_count, n_avail)
        arr = np.frombuffer(raw, dtype=struct_dt, count=n_read, offset=offset)
        pts = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32)
    else:
        raise ValueError(
            f"Unsupported PCD DATA mode '{data_mode}' in {path}; use ascii or binary"
        )

    finite = np.all(np.isfinite(pts), axis=1)
    return pts[finite]


def save_pcd_xyz(path: Path, points_xyz: np.ndarray, binary: bool = True) -> None:
    """Save an (N, 3) float32 XYZ array to standard PCL PCD v0.7 format."""
    pts = np.asarray(points_xyz, dtype=np.float32).reshape(-1, 3)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    n = len(pts)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        f"DATA {'binary' if binary else 'ascii'}\n"
    ).encode("ascii")

    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if binary:
        out_path.write_bytes(header + pts.astype("<f4").tobytes())
    else:
        body = "\n".join(f"{p[0]:.5f} {p[1]:.5f} {p[2]:.5f}" for p in pts) + ("\n" if n else "")
        out_path.write_bytes(header + body.encode("ascii"))


def voxel_downsample(points_xyz: np.ndarray, voxel_size: float) -> np.ndarray:
    """Fast vectorized voxel-grid centroid downsampling."""
    pts = np.asarray(points_xyz, dtype=np.float32).reshape(-1, 3)
    if len(pts) == 0 or voxel_size <= 0.0:
        return pts
    keys = np.floor(pts / float(voxel_size)).astype(np.int64)
    _, inv, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    sums = np.zeros((len(counts), 3), dtype=np.float64)
    np.add.at(sums, inv, pts)
    return (sums / counts[:, None]).astype(np.float32)


def pack_xyz_pointcloud2(points_xyz: np.ndarray) -> Tuple[bytes, int]:
    """Pack (N, 3) float32 points into little-endian 12-byte XYZ PointCloud2 buffer."""
    pts = np.asarray(points_xyz, dtype="<f4").reshape(-1, 3)
    return pts.tobytes(), len(pts)


def unpack_xyz_pointcloud2(data: bytes, fields, point_step: int, total_points: int, is_bigendian: bool) -> np.ndarray:
    """Extract float32 (N, 3) XYZ points from a ROS 2 PointCloud2 message."""
    offsets = {}
    for f in fields:
        if f.name in ("x", "y", "z") and f.datatype == 7:  # PointField.FLOAT32 == 7
            offsets[f.name] = f.offset
    if len(offsets) != 3 or total_points <= 0 or point_step < 12:
        return np.zeros((0, 3), dtype=np.float32)
    endian = ">" if is_bigendian else "<"
    n_avail = min(total_points, len(data) // point_step)
    if n_avail <= 0:
        return np.zeros((0, 3), dtype=np.float32)
    raw = np.frombuffer(data, dtype=np.uint8, count=n_avail * point_step).reshape(n_avail, point_step)
    f_dt = np.dtype(endian + "f4")
    x = np.frombuffer(raw[:, offsets["x"]:offsets["x"] + 4].tobytes(), dtype=f_dt)
    y = np.frombuffer(raw[:, offsets["y"]:offsets["y"] + 4].tobytes(), dtype=f_dt)
    z = np.frombuffer(raw[:, offsets["z"]:offsets["z"] + 4].tobytes(), dtype=f_dt)
    pts = np.column_stack([x, y, z]).astype(np.float32)
    return pts[np.all(np.isfinite(pts), axis=1)]
