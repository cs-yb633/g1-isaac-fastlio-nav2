"""Polar Scan Context retrieval for gravity-aligned, local XYZ keyframes."""

from dataclasses import dataclass
import math
from typing import Dict, List

import numpy as np


@dataclass(frozen=True)
class ScanMatch:
    """Rotate the query cloud by yaw_rad to align it with keyframe_id for ICP."""

    keyframe_id: int
    yaw_rad: float
    score: float


@dataclass(frozen=True)
class _Context:
    ring_key: np.ndarray
    spectrum: np.ndarray
    occupied_sectors: int


def _check_count(value: int, name: str) -> None:
    if not isinstance(value, (int, np.integer)) or value < 1:
        raise ValueError(f"{name} must be a positive integer")


class ScanContextIndex:
    """L2 Ring Key shortlist followed by exhaustive circular sector alignment."""

    def __init__(
        self,
        *,
        rings: int = 20,
        sectors: int = 60,
        max_range: float = 40.0,
        min_z: float = -2.0,
        max_z: float = 4.0,
        min_keyframe_gap: int = 15,
        shortlist_size: int = 10,
    ) -> None:
        _check_count(rings, "rings")
        _check_count(sectors, "sectors")
        _check_count(min_keyframe_gap, "min_keyframe_gap")
        _check_count(shortlist_size, "shortlist_size")
        if not math.isfinite(max_range) or max_range <= 0:
            raise ValueError("max_range must be positive and finite")
        if not (math.isfinite(min_z) and math.isfinite(max_z) and min_z < max_z):
            raise ValueError("expected finite min_z < max_z")
        self.rings = rings
        self.sectors = sectors
        self.max_range = max_range
        self.min_z = min_z
        self.max_z = max_z
        self.min_keyframe_gap = min_keyframe_gap
        self.shortlist_size = shortlist_size
        self._contexts: Dict[int, _Context] = {}

    def describe(self, points: np.ndarray) -> np.ndarray:
        """Maximum height above min_z in each bin, with zero reserved for no return."""
        xyz = np.asarray(points, dtype=np.float64)
        if xyz.ndim != 2 or xyz.shape[1] != 3:
            raise ValueError("expected an (N, 3) XYZ cloud")
        x, y, z = xyz[np.isfinite(xyz).all(axis=1)].T
        radius = np.hypot(x, y)
        # Float32 LiDAR coordinates can cross an exact bin edge after rotation.
        eps = np.finfo(np.float32).eps
        mask = (
            (radius > 0) & (radius <= self.max_range * (1.0 + eps))
            & (z >= self.min_z) & (z <= self.max_z)
        )
        ring = np.floor(radius[mask] * (1.0 + eps) * self.rings / self.max_range).astype(int)
        ring = np.minimum(ring, self.rings - 1)
        # Center sector zero on +X. This keeps axis-aligned walls off bin boundaries.
        angles = np.arctan2(y[mask], x[mask])
        sector = np.floor((angles + eps) * self.sectors / math.tau + 0.5).astype(int) % self.sectors
        cells = np.zeros((self.rings, self.sectors))
        np.maximum.at(cells, (ring, sector), np.maximum(z[mask] - self.min_z, 1e-3))
        return cells

    def _context(self, points: np.ndarray) -> _Context:
        cells = self.describe(points)
        norms = np.linalg.norm(cells, axis=0)
        unit = np.divide(cells, norms, out=np.zeros_like(cells), where=norms > 0)
        return _Context(cells.mean(axis=1), np.fft.rfft(unit, axis=1), int(np.count_nonzero(norms)))

    def _insert(self, keyframe_id: int, context: _Context) -> None:
        if keyframe_id in self._contexts:
            raise ValueError(f"duplicate keyframe_id {keyframe_id}")
        if context.occupied_sectors:
            self._contexts[keyframe_id] = context

    def add(self, keyframe_id: int, points: np.ndarray) -> None:
        self._insert(keyframe_id, self._context(points))

    def query(self, keyframe_id: int, points: np.ndarray, top_k: int = 3) -> List[ScanMatch]:
        return self._search(keyframe_id, self._context(points), top_k)

    def query_and_add(self, keyframe_id: int, points: np.ndarray, top_k: int = 3) -> List[ScanMatch]:
        """Online retrieval and insertion with a single descriptor computation."""
        query = self._context(points)
        matches = self._search(keyframe_id, query, top_k)
        self._insert(keyframe_id, query)
        return matches

    def _search(self, keyframe_id: int, query: _Context, top_k: int) -> List[ScanMatch]:
        _check_count(top_k, "top_k")
        eligible = [
            i for i in self._contexts if abs(keyframe_id - i) >= self.min_keyframe_gap
        ]
        if not eligible or not query.occupied_sectors:
            return []
        keys = np.array([self._contexts[i].ring_key for i in eligible])
        distances = np.linalg.norm(keys - query.ring_key, axis=1)
        shortlist = np.argsort(distances, kind="stable")[:max(self.shortlist_size, top_k)]

        matches = []
        conjugate = query.spectrum.conj()
        for k in shortlist:
            i = eligible[k]
            ref = self._contexts[i]
            # Circular cross-correlation sums column cosines for every shift.
            # Dividing by the larger support penalizes matches on tiny overlaps.
            cross = np.sum(ref.spectrum * conjugate, axis=0)
            cosines = np.fft.irfft(cross, n=self.sectors)
            shift = int(np.argmax(cosines))
            score = cosines[shift] / max(ref.occupied_sectors, query.occupied_sectors)
            yaw = math.remainder(shift * math.tau / self.sectors, math.tau)
            matches.append(ScanMatch(i, yaw, float(np.clip(score, 0.0, 1.0))))
        return sorted(matches, key=lambda m: m.score, reverse=True)[:top_k]
