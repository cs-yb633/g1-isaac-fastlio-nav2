"""Append-only odometry and gravity-aligned local clouds for online and offline PGO."""

from collections.abc import Sequence
from copy import copy
from dataclasses import dataclass
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Optional
import zlib

import numpy as np

from g1_nav_localization.pcd_io import load_pcd_xyz, save_pcd_xyz


# Match the default per-axis bound of FastLioOdomBridge, including the endpoints.
MAX_ABS_POSITION_M = 1000.0


def check_coordinates(values, label: str) -> None:
    if not np.all(np.abs(values) <= MAX_ABS_POSITION_M):
        raise ValueError(f"{label} must be finite and within ±{MAX_ABS_POSITION_M:g} m per axis")


@dataclass(frozen=True)
class Keyframe:
    stamp_sec: float
    pose: np.ndarray  # x, y, yaw in odometry coordinates
    z: float
    points: np.ndarray  # local XYZ with roll and pitch already compensated


def _pose(value) -> np.ndarray:
    pose = np.asarray(value, dtype=np.float64)
    if pose.shape != (3,) or not np.isfinite(pose).all():
        raise ValueError("Expected finite [x, y, yaw]")
    check_coordinates(pose[:2], "Keyframe XY")
    return pose


def is_keyframe(
    previous_pose: Optional[np.ndarray], pose: np.ndarray, translation_m: float, rotation_rad: float
) -> bool:
    """Compare to the last accepted pose. A zero threshold accepts every scan."""
    if not all(math.isfinite(t) and t >= 0 for t in (translation_m, rotation_rad)):
        raise ValueError("Keyframe thresholds must be finite and non-negative")
    current = _pose(pose)
    if previous_pose is None:
        return True
    dx, dy, dyaw = current - _pose(previous_pose)
    return math.hypot(dx, dy) >= translation_m or abs(math.remainder(dyaw, math.tau)) >= rotation_rad


@dataclass(frozen=True)
class KeyframeMetadata:
    stamp_sec: float
    pose: np.ndarray
    z: float
    point_count: int
    crc32: int


def _checksum(points: np.ndarray) -> int:
    return zlib.crc32(np.ascontiguousarray(points, dtype="<f4"))


def _check_cloud_layout(path: Path, count: int) -> None:
    # The general PCD loader tolerates short reads and ignores trailing data.
    # A committed keyframe has a fixed binary XYZ schema and an exact byte count.
    expected = {
        "VERSION": "0.7", "FIELDS": "x y z", "SIZE": "4 4 4", "TYPE": "F F F",
        "COUNT": "1 1 1", "WIDTH": str(count), "HEIGHT": "1", "POINTS": str(count),
        "VIEWPOINT": "0 0 0 1 0 0 0", "DATA": "binary",
    }
    with path.open("rb") as stream:
        while "DATA" in expected:
            line = stream.readline(1024)
            if not line.endswith(b"\n"):
                raise ValueError("Invalid PCD header")
            fields = line.decode("ascii").split()
            if not fields or fields[0].startswith("#"):
                continue
            if expected.pop(fields[0], None) != " ".join(fields[1:]):
                raise ValueError(f"Invalid or duplicate PCD {fields[0]}")
        offset = stream.tell()
        if expected or stream.seek(0, 2) - offset != count * 12:
            raise ValueError("Incomplete PCD header or incorrect XYZ payload length")


class KeyframeStore(Sequence):
    """Single-writer store with a metadata-only index and lazily loaded clouds.

    Commit a whole directory per frame by renaming it on the same filesystem.
    Interrupted writes leave only hidden staging directories, ignored on reopen.
    """

    def __init__(self, directory: Path):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self._records = []
        for path in sorted(self.directory.iterdir()):
            if not path.name.isdecimal():
                continue
            index = len(self)
            if path != self._path(index) or not (path / "cloud.pcd").is_file():
                raise ValueError(f"Missing or incomplete keyframe {index} in {self.directory}")
            try:
                data = json.loads((path / "pose.json").read_text(encoding="utf-8"))
                if (not isinstance(data, dict) or type(data.get("id")) is not int
                        or data.pop("id") != index):
                    raise ValueError("Frame ID mismatch")
                if not isinstance(data.get("pose"), list) or any(
                    type(v) not in (int, float)
                    for v in (data.get("stamp_sec"), data.get("z"), *data["pose"])
                ):
                    raise ValueError("Expected numeric timestamp, elevation and pose")
                self._records.append(self._validate(**data))
            except (TypeError, ValueError, OverflowError, OSError) as error:
                raise ValueError(f"Invalid keyframe metadata at {path}: {error}") from error

    def _path(self, index: int) -> Path:
        return self.directory / f"{index:08d}"

    def _validate(self, stamp_sec, pose, z, point_count, crc32) -> KeyframeMetadata:
        stamp_sec, z = float(stamp_sec), float(z)
        # Existing simulation recordings can start at time zero.
        if not math.isfinite(stamp_sec) or stamp_sec < 0:
            raise ValueError("Expected a finite non-negative timestamp")
        check_coordinates(z, "Keyframe elevation")
        if self._records and stamp_sec <= self._records[-1].stamp_sec:
            raise ValueError("Keyframe timestamps must increase strictly")
        if type(point_count) is not int or point_count <= 0:
            raise ValueError("Expected a positive point count")
        if type(crc32) is not int or not 0 <= crc32 <= 0xFFFFFFFF:
            raise ValueError("Invalid cloud checksum")
        pose = _pose(pose).copy()
        pose.setflags(write=False)
        return KeyframeMetadata(stamp_sec, pose, z, point_count, crc32)

    @property
    def metadata(self) -> tuple[KeyframeMetadata, ...]:
        return tuple(self._records)

    @property
    def poses(self) -> np.ndarray:
        """Return an independent (N, 3) array without loading point clouds."""
        return np.asarray([r.pose for r in self._records], dtype=np.float64).reshape(-1, 3)

    def snapshot(self):
        """Freeze the index for a background export. Committed clouds never change."""
        view = copy(self)
        view._records = tuple(self._records)
        return view

    def __len__(self) -> int:
        return len(self._records)

    def __getitem__(self, index):
        if isinstance(index, slice):
            return [self[i] for i in range(*index.indices(len(self)))]
        record = self._records[index]
        path = self._path(index % len(self)) / "cloud.pcd"
        # Sequence treats IndexError as EOF. A malformed PCD header must fail the replay.
        try:
            _check_cloud_layout(path, record.point_count)
            points = load_pcd_xyz(path)
            check_coordinates(points, "Local XYZ")
        except (IndexError, KeyError, ValueError, TypeError) as error:
            raise ValueError(f"Damaged keyframe cloud at {path}: {error}") from error
        if len(points) != record.point_count or _checksum(points) != record.crc32:
            raise ValueError(f"Damaged keyframe cloud at {path}")
        return Keyframe(record.stamp_sec, record.pose, record.z, points)

    def append(self, frame: Keyframe) -> None:
        if isinstance(self._records, tuple):
            raise TypeError("Cannot append to a keyframe snapshot")
        points = np.asarray(frame.points, dtype=np.float32)
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError("Expected (N, 3) XYZ points")
        check_coordinates(points, "Local XYZ")
        record = self._validate(frame.stamp_sec, frame.pose, frame.z, len(points), _checksum(points))
        index = len(self)
        target = self._path(index)
        if target.exists():
            raise FileExistsError(f"Keyframe already exists at {target}")
        with TemporaryDirectory(dir=self.directory, prefix=".writing-") as tmp:
            staging = Path(tmp)
            save_pcd_xyz(staging / "cloud.pcd", points, binary=True)
            data = dict(vars(record), id=index, pose=record.pose.tolist())
            (staging / "pose.json").write_text(json.dumps(data) + "\n", encoding="utf-8")
            staging.rename(target)
        self._records.append(record)
