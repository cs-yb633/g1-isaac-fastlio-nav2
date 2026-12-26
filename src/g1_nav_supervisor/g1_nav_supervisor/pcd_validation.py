"""Strict, streaming validation for the ASCII and little-endian PCD map formats."""

from ctypes import c_float
import math
import os
import struct


# Match the absolute position envelope of the FAST-LIO bridge.
MAX_ABS_POSITION_M = 1000.0
# g1_3d_localizer downsamples float32 XYZ before either ICP entry point.
_VOXEL_M = c_float(0.15).value
_MIN_VOXELS = 10
_FIELD_TYPES = {
    ("F", 4): "f", ("F", 8): "d",
    ("I", 1): "b", ("I", 2): "h", ("I", 4): "i",
    ("U", 1): "B", ("U", 2): "H", ("U", 4): "I",
}
_HEADER_KEYS = {"VERSION", "FIELDS", "SIZE", "TYPE", "COUNT", "WIDTH",
                "HEIGHT", "VIEWPOINT", "POINTS", "DATA"}


def _positive(value):
    if not value.isdecimal() or int(value) <= 0:
        raise ValueError("expected a positive PCD dimension, count or size")
    return int(value)


def _header(stream):
    header = {}
    while "DATA" not in header:
        raw = stream.readline(4096)
        if not raw.endswith(b"\n") or stream.tell() > 65536:
            raise ValueError("missing, truncated or oversized PCD header")
        line = raw.decode("ascii").strip()
        if not line or line.startswith("#"):
            continue
        key, *values = line.split()
        if key not in _HEADER_KEYS or key in header or not values:
            raise ValueError(f"invalid or duplicate PCD header field: {key}")
        if key == "DATA" and not line.startswith("DATA "):
            raise ValueError("expected the localizer's DATA separator")
        header[key] = values

    if header.get("VERSION", ["0.7"]) not in ([".7"], ["0.7"]):
        raise ValueError("unsupported PCD version")
    if "VIEWPOINT" in header:
        pose = header["VIEWPOINT"]
        if len(pose) != 7 or not all(math.isfinite(float(v)) for v in pose):
            raise ValueError("invalid PCD VIEWPOINT")
    for name in ("WIDTH", "HEIGHT", "POINTS", "DATA"):
        if len(header.get(name, [])) != 1:
            raise ValueError(f"missing or malformed PCD {name}")
    width, height, points = (_positive(header[k][0]) for k in ("WIDTH", "HEIGHT", "POINTS"))
    if width * height != points:
        raise ValueError("PCD dimensions disagree with POINTS")

    fields = header.get("FIELDS", [])
    if len(fields) != len(set(fields)) or not {"x", "y", "z"} <= set(fields):
        raise ValueError("expected unique PCD fields including x, y and z")
    sizes, types = header.get("SIZE", []), header.get("TYPE", [])
    counts = header.get("COUNT", ["1"] * len(fields))
    if len(fields) != len(sizes) or len(fields) != len(types) or counts != ["1"] * len(fields):
        raise ValueError("expected matching scalar PCD SIZE, TYPE and COUNT")
    try:
        codes = "".join(_FIELD_TYPES[t, _positive(s)] for t, s in zip(types, sizes))
    except KeyError as exc:
        raise ValueError(f"unsupported PCD TYPE/SIZE: {exc}") from exc
    return header["DATA"][0], points, codes, tuple(fields.index(axis) for axis in "xyz")


def _ascii_rows(stream, codes):
    while True:
        line = stream.readline(65536)
        if not line:
            return
        values = line.split()
        if len(line) >= 65536 or len(values) != len(codes) or b"_" in line:
            raise ValueError("malformed ASCII PCD row")
        row = tuple(float(v) if code in "fd" else int(v) for code, v in zip(codes, values))
        try:
            struct.pack("<" + codes, *row)
        except (struct.error, OverflowError) as exc:
            raise ValueError("ASCII PCD value outside declared field range") from exc
        yield row


def _binary_rows(stream, codes, points):
    record = struct.Struct("<" + codes)
    if os.fstat(stream.fileno()).st_size - stream.tell() != record.size * points:
        raise ValueError("binary PCD payload size mismatch")
    while points:
        count = min(points, 4096)
        chunk = stream.read(count * record.size)
        if len(chunk) != count * record.size:
            raise ValueError("truncated binary PCD")
        yield from record.iter_unpack(chunk)
        points -= count


def _voxel_index(value):
    # Match both float32 roundings in the localizer's floor(points / voxel_size).
    coordinate = c_float(value).value
    return math.floor(c_float(coordinate / _VOXEL_M).value)


def validate_pcd(path):
    with path.open("rb") as stream:
        mode, points, codes, xyz = _header(stream)
        if mode == "ascii":
            rows = _ascii_rows(stream, codes)
        elif mode == "binary":
            rows = _binary_rows(stream, codes, points)
        else:
            raise ValueError(f"unsupported PCD DATA: {mode}")
        count = 0
        voxels = set()
        for count, row in enumerate(rows, 1):
            if not all(math.isfinite(value) for value in row):
                raise ValueError(f"non-finite value in PCD point {count}")
            if any(abs(row[i]) > MAX_ABS_POSITION_M for i in xyz):
                raise ValueError(f"PCD point {count} exceeds {MAX_ABS_POSITION_M:g} m")
            if len(voxels) < _MIN_VOXELS:
                voxels.add(tuple(_voxel_index(row[i]) for i in xyz))
        if count != points:
            raise ValueError(f"PCD expected {points} points, found {count}")
        if len(voxels) < _MIN_VOXELS:
            raise ValueError(f"ICP requires at least {_MIN_VOXELS} occupied 0.15 m voxels")
    return f"{path} {mode}, {count} valid points"
