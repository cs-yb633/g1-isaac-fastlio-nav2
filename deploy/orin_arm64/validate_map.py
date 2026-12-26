"""Read-only Orin host check for the Nav2 grid and the ICP prior, before Compose starts."""

from itertools import islice
import math
import os
from pathlib import Path
import re
import sys

import numpy as np
import yaml


# Match fastlio_bridge_logic, g1_3d_localizer and the ICP minimum after downsampling.
MAX_ABS_M = 1000.0
VOXEL_M = 0.15
MIN_VOXELS = 10


def require(condition, message):
    if not condition:
        raise ValueError(message)


class MapLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        data = super().construct_mapping(node, deep)
        require(len(data) == len(node.value), "duplicate YAML key")
        return data


def map_file(directory, name):
    require(isinstance(name, str) and name.strip(), "expected a relative filename")
    relative = Path(name)
    require(not relative.is_absolute() and ".." not in relative.parts,
            f"expected a path inside the map directory: {name}")
    path = directory
    for part in relative.parts:
        path /= part
        # An absolute symlink on the host can point elsewhere under /workspace/maps.
        require(not path.is_symlink() or not os.path.isabs(os.readlink(path)),
                f"absolute symlink in map path: {path}")
    require(path.is_file() and directory.resolve() in path.resolve().parents,
            f"missing or external map file: {path}")
    return path


def check_image(path):
    with path.open("rb") as stream:
        if stream.read(8) == b"\x89PNG\r\n\x1a\n":
            from PIL import Image
            # Pillow.verify stops before checking the final IEND checksum.
            stream.seek(-12, 2)
            require(stream.read() == b"\0\0\0\0IEND\xaeB\x60\x82", f"invalid PNG trailer: {path}")
            with Image.open(path) as image:
                image.verify()
            # verify checks chunk CRCs, load forces decoding of the entire raster.
            with Image.open(path) as image:
                image.load()
                return image.size
        stream.seek(0)
        raw = stream.read()

    header = re.match(rb"(P[25])(?:\s|#[^\n]*\n)+(\d+)(?:\s|#[^\n]*\n)+"
                      rb"(\d+)(?:\s|#[^\n]*\n)+(\d+)(?:\r\n|\s)", raw)
    require(header, f"invalid PGM or PNG: {path}")
    width, height, maximum = map(int, header.group(2, 3, 4))
    require(width > 0 and height > 0 and 0 < maximum <= 255, "invalid 8-bit PGM dimensions or maximum")
    # Do not strip whitespace: a P5 pixel can itself be a newline, space or '#'.
    pixels = memoryview(raw)[header.end():]
    if header[1] == b"P2":
        samples = re.sub(rb"#[^\n]*", b"", pixels).split()
        require(all(token.isdigit() for token in samples), "invalid P2 sample")
        pixels = bytes(map(int, samples))
    require(len(pixels) == width * height, f"PGM raster length mismatch: {path}")
    require(maximum == 255 or max(pixels) <= maximum, "PGM pixel exceeds maximum")
    return width, height


def number(value):
    require(type(value) in (int, float) and math.isfinite(value), "expected a finite map number")
    return value


def check_grid(directory):
    path = map_file(directory, "map.yaml")
    require(path.stat().st_size <= 65536, "oversized map.yaml")
    data = yaml.load(path.read_text(encoding="utf-8"), Loader=MapLoader)
    require(isinstance(data, dict), "map.yaml must contain a mapping")
    missing = {"resolution", "image", "origin", "negate", "free_thresh", "occupied_thresh"} - data.keys()
    require(not missing, f"map.yaml missing keys: {sorted(missing)}")
    require(data.get("mode", "trinary") in ("trinary", "scale", "raw"), "invalid map mode")
    require(np.finfo(np.float32).tiny <= number(data["resolution"]) <= MAX_ABS_M,
            "invalid map resolution")
    origin = data["origin"]
    require(isinstance(origin, list) and len(origin) == 3, "expected origin [x, y, yaw]")
    require(all(abs(number(v)) <= MAX_ABS_M for v in origin[:2]), "map origin outside coordinate bounds")
    number(origin[2])
    require(type(data["negate"]) is int and data["negate"] in (0, 1), "negate must be 0 or 1")
    require(0 <= number(data["free_thresh"]) < number(data["occupied_thresh"]) <= 1,
            "invalid occupancy thresholds")
    return check_image(map_file(directory, data["image"]))


def pcd_header(stream):
    keys = {"VERSION", "FIELDS", "SIZE", "TYPE", "COUNT", "WIDTH", "HEIGHT",
            "VIEWPOINT", "POINTS", "DATA"}
    meta = {}
    while True:
        line = stream.readline(65537)
        require(line.endswith(b"\n") and stream.tell() <= 65536, "invalid or truncated PCD header")
        line = line.decode("ascii").strip()
        if not line or line.startswith("#"):
            continue
        key, *values = line.split()
        require(key in keys and key not in meta and values, f"invalid or duplicate PCD key: {key}")
        meta[key] = values
        if key == "DATA":
            # The localizer looks for this literal separator, even for binary payloads.
            require(line.startswith("DATA ") and values in (["ascii"], ["binary"]), "unsupported PCD DATA")
            break

    missing = {"FIELDS", "TYPE", "SIZE", "WIDTH", "HEIGHT", "POINTS"} - meta.keys()
    require(not missing, f"missing PCD header fields: {sorted(missing)}")
    if "VERSION" in meta:
        require(meta["VERSION"] in ([".7"], ["0.7"]), "unsupported PCD version")
    if "VIEWPOINT" in meta:
        require(len(meta["VIEWPOINT"]) == 7 and all(math.isfinite(float(v)) for v in meta["VIEWPOINT"]),
                "invalid PCD VIEWPOINT")
    for key in ("WIDTH", "HEIGHT", "POINTS"):
        require(len(meta[key]) == 1 and meta[key][0].isdigit(), f"invalid PCD {key}")
    width, height, points = (int(meta[k][0]) for k in ("WIDTH", "HEIGHT", "POINTS"))
    require(width * height == points and points >= MIN_VOXELS, "invalid or insufficient PCD point count")

    names = meta["FIELDS"]
    counts = list(map(int, meta.get("COUNT", ["1"] * len(names))))
    require(len(names) == len(set(names)) == len(meta["SIZE"]) == len(meta["TYPE"]) == len(counts)
            and set("xyz").issubset(names), "inconsistent PCD fields or missing XYZ")
    require(all(c > 0 for c in counts) and sum(counts) <= 65536, "invalid PCD COUNT")
    fields = []
    for name, kind, size, count in zip(names, meta["TYPE"], meta["SIZE"], counts):
        require(kind + size in ("F4", "F8", "I1", "I2", "I4", "U1", "U2", "U4"),
                f"invalid PCD field: {name}")
        if name in ("x", "y", "z"):
            require(count == 1, f"expected scalar PCD {name}")
        fields.append((name, "<" + kind.lower() + size, () if count == 1 else (count,)))
    dtype = np.dtype(fields)
    require(0 < dtype.itemsize <= 65536, "invalid PCD record size")
    if meta["DATA"] == ["ascii"]:
        # pcd_io.load_pcd_xyz indexes ASCII columns by field index.
        last_axis = max(names.index(axis) for axis in "xyz")
        require(all(c == 1 for c in counts[:last_axis]), "ambiguous ASCII XYZ offsets")
    return meta["DATA"][0], points, dtype, sum(counts)


def xyz_blocks(stream, mode, points, dtype, columns):
    # Limit temporary allocations independently of the declared POINTS.
    block_bytes = 4 * 1024 * 1024
    if mode == "binary":
        offset = stream.tell()
        require(stream.seek(0, 2) - offset == points * dtype.itemsize, "binary PCD payload length mismatch")
        stream.seek(offset)
        remaining = points
        while remaining:
            size = min(remaining, block_bytes // dtype.itemsize)
            rows = np.fromfile(stream, dtype=dtype, count=size)
            require(len(rows) == size, "truncated binary PCD")
            yield np.column_stack([rows[axis] for axis in "xyz"]).astype(np.float64)
            remaining -= size
        return
    indices = [dtype.names.index(axis) for axis in "xyz"]
    rows_per_block = min(16384, block_bytes // (8 * columns))
    while True:
        lines = list(islice(stream, rows_per_block))
        if not lines:
            break
        rows = np.loadtxt(lines, comments=None, ndmin=2)
        require(rows.shape[1] == columns, "wrong ASCII PCD column count")
        yield rows[:, indices]


def check_pcd(directory):
    path = map_file(directory, "map_3d.pcd")
    seen = 0
    voxels = set()
    with path.open("rb") as stream:
        mode, points, dtype, columns = pcd_header(stream)
        for xyz in xyz_blocks(stream, mode, points, dtype, columns):
            require(np.all(np.abs(xyz) <= MAX_ABS_M), "non-finite or out-of-range PCD XYZ")
            seen += len(xyz)
            if len(voxels) < MIN_VOXELS:
                for key in np.floor(xyz.astype(np.float32) / VOXEL_M):
                    voxels.add(tuple(key))
                    if len(voxels) >= MIN_VOXELS:
                        break
    require(seen == points, f"PCD declared {points} points, read {seen}")
    require(len(voxels) >= MIN_VOXELS, f"ICP needs at least {MIN_VOXELS} occupied {VOXEL_M} m voxels")
    return seen


def main(directory):
    try:
        require(not directory.is_symlink(), "expected a regular map directory under maps/")
        width, height = check_grid(directory)
        points = check_pcd(directory)
    except (ValueError, KeyError, OSError, OverflowError, yaml.YAMLError, ImportError, SyntaxError) as exc:
        print(f"Map check failed ({directory}): {exc}", file=sys.stderr)
        return 1
    print(f"Map OK ({directory}): grid={width}x{height}, PCD={points} points")
    return 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("Usage: validate_map.py MAP_DIRECTORY")
    sys.exit(main(Path(sys.argv[1])))
