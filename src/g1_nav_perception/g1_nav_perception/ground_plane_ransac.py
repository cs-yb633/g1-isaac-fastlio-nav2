"""Local ground and drop detection for voxel-filtered base_footprint clouds."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import binary_opening, convolve


@dataclass(frozen=True)
class GroundConfig:
    max_slope_deg: float = 15.0
    max_ground_offset: float = 0.05
    inlier_threshold: float = 0.02
    min_inliers: int = 12
    min_obstacle_height: float = 0.06
    max_obstacle_height: float = 1.65
    negative_threshold: float = -0.12
    confirmation_frames: int = 2

    def __post_init__(self):
        if not (0 <= self.max_slope_deg < 90 and 0 <= self.max_ground_offset):
            raise ValueError("Invalid ground slope or offset limit")
        if not (self.negative_threshold < 0 < self.inlier_threshold
                < self.min_obstacle_height < self.max_obstacle_height):
            raise ValueError("Invalid signed height thresholds")
        if self.min_inliers < 3 or self.confirmation_frames < 1:
            raise ValueError("Invalid inlier or confirmation count")


@dataclass(frozen=True)
class GroundResult:
    plane: np.ndarray  # Unit upward normal followed by d, i.e. n.p + d = 0
    fallback: bool
    ground: np.ndarray
    inliers: np.ndarray  # Observed local support, never extrapolated or from fallback
    obstacles: np.ndarray
    ceiling: np.ndarray
    negative: np.ndarray  # Measured below-ground points in the forward band
    virtual_obstacles: np.ndarray  # Confirmed drops and holes only


def _signed_height(points, plane):
    return np.einsum("ij,j->i", points, plane[:3]) + plane[3]


def _fit_ground(points, config):
    """Return an upward plane and observed support, or None if unreliable."""
    angle = math.radians(config.max_slope_deg)
    min_nz = math.cos(angle) - 1e-12
    # In base_footprint a walkable plane must pass close to the feet. This
    # prevents a large lower landing or a raised platform from winning by area.
    x, y, z = points.T
    local = (x >= 0) & (x <= 2.0) & (np.abs(y) <= 1.0)
    plausible = np.abs(z) <= (
        config.max_ground_offset + math.tan(angle) * np.hypot(x, y) + config.inlier_threshold
    )
    candidates = points[local & plausible]
    if len(candidates) < config.min_inliers:
        return None

    # Bound the consensus matrix even for full-resolution depth input.
    rng = np.random.default_rng(42)
    sample = candidates
    if len(sample) > 1536:
        sample = sample[rng.choice(len(sample), 1536, replace=False)]
    triples = rng.integers(len(sample), size=(96, 3))
    # Some trials sample only the nearest surface before a possible step.
    near = np.flatnonzero(sample[:, 0] < 0.9)
    if len(near) >= config.min_inliers:
        triples[:32] = rng.choice(near, size=(32, 3))
    a, b, c = sample[triples].transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1)
    valid = (lengths > 1e-8) & (np.abs(normals[:, 2]) >= min_nz * lengths)
    normals = normals[valid] / lengths[valid, None]
    normals[normals[:, 2] < 0] *= -1
    offsets = -np.einsum("ij,ij->i", normals, a[valid])
    valid = np.abs(offsets) <= config.max_ground_offset * normals[:, 2] + 1e-12
    if not valid.any():
        return None
    normals, offsets = normals[valid], offsets[valid]
    distances = np.abs(np.einsum("ij,kj->ik", normals, sample) + offsets[:, None])
    # Prefer consensus with low residuals, giving nearby support extra weight.
    votes = np.maximum(0, 1.0 - (distances / config.inlier_threshold) ** 2)
    votes[:, near] *= 2.0
    best = votes.sum(axis=1).argmax()
    plane = np.r_[normals[best], offsets[best]]

    # Orthogonal least squares on all inliers, then re-evaluate membership.
    for _ in range(2):
        inliers = candidates[np.abs(_signed_height(candidates, plane)) <= config.inlier_threshold]
        if len(inliers) < config.min_inliers:
            return None
        center = inliers.mean(axis=0)
        centered = inliers - center
        try:
            values, axes = np.linalg.eigh(centered.T @ centered / len(inliers))
        except np.linalg.LinAlgError:
            return None
        # A line or tiny patch cannot constrain both pitch and roll.
        if values[1] < 0.025 ** 2:
            return None
        normal = axes[:, 0]
        if normal[2] < 0:
            normal = -normal
        offset = -normal @ center
        if normal[2] < min_nz or abs(offset) > config.max_ground_offset * normal[2] + 1e-12:
            return None
        plane = np.r_[normal, offset]
    support = np.abs(_signed_height(candidates, plane)) <= config.inlier_threshold
    return plane, candidates[support]


class GroundSegmenter:
    """Process consecutive sensor frames. Reset on clock jumps or stream gaps."""

    # Base-relative footfall region, x=[0.30, 1.80) and y=[-0.50, 0.50) m.
    _origin = np.array([0.30, -0.50])
    _cell = 0.10
    _shape = (15, 10)

    def __init__(self, config=GroundConfig()):
        self.config = config
        self.reset()

    def reset(self):
        self._plane = np.array([0.0, 0.0, 1.0, 0.0])
        self._streak = np.zeros(self._shape, dtype=np.int32)

    def _risk_points(self, points, heights, fallback):
        config = self.config
        xy = (points[:, :2] - self._origin) / self._cell + 1e-6
        band = ((xy >= 0) & (xy < self._shape)).all(axis=1)
        cells = xy[band].astype(int)
        indices = np.ravel_multi_index(cells.T, self._shape)
        h = heights[band]

        def counts(ids):
            return np.bincount(ids, minlength=self._streak.size).reshape(self._shape)

        below = h < config.negative_threshold
        drops = counts(indices[below])
        # Require spatial support even when a persistent isolated outlier
        # survives the upstream radius filter.
        risk = (drops > 0) & (convolve(drops, np.ones((3, 3)), mode="constant") >= 3)
        if not fallback:
            # A hole must have reliable floor returns both nearer and farther
            # in its lane. Never treat the end of the FOV as a cliff.
            floor = counts(indices[np.abs(h) <= config.inlier_threshold]) >= 3
            before = np.logical_or.accumulate(floor, axis=0)
            after = np.logical_or.accumulate(floor[::-1], axis=0)[::-1]
            empty = before & after & (counts(indices) == 0)
            risk |= binary_opening(empty, structure=np.ones((2, 2)))

        self._streak = np.where(risk, np.minimum(self._streak + 1, config.confirmation_frames), 0)
        confirmed = np.argwhere(self._streak >= config.confirmation_frames)
        xy = self._origin + (confirmed + 0.5) * self._cell
        nx, ny, nz, d = self._plane
        ground_z = -(nx * xy[:, 0] + ny * xy[:, 1] + d) / nz
        # Keep synthetic marks above the costmap's z origin even downhill.
        virtual = np.column_stack((xy, np.maximum(ground_z, 0.0) + 0.2))
        return points[band][below], virtual

    def segment(self, points) -> GroundResult:
        points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        fit = _fit_ground(points, self.config)
        inliers = np.empty((0, 3))
        if fit is not None:
            self._plane, inliers = fit
        # Ignore sub-micrometre roundoff at thresholds from FLOAT32 messages.
        heights = _signed_height(points, self._plane).round(7)
        negative, virtual = self._risk_points(points, heights, fit is None)
        raised = heights >= self.config.min_obstacle_height
        ceiling = heights > self.config.max_obstacle_height
        ground = ~raised & (heights >= self.config.negative_threshold)
        return GroundResult(
            plane=self._plane.copy(),
            fallback=fit is None,
            ground=points[ground],
            inliers=inliers,
            obstacles=points[raised & ~ceiling],
            ceiling=points[ceiling],
            negative=negative,
            virtual_obstacles=virtual,
        )
