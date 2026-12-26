"""Planar polyline distances shared by the cart audit and visualizer."""

import numpy as np


def point_to_path(points, path):
    """Euclidean distance to the piecewise linear path, including its endpoints."""
    delta = np.diff(path, axis=0)
    length2 = np.sum(delta**2, axis=1)
    offset = points[:, None] - path[:-1]
    fraction = np.sum(offset * delta, axis=-1) / np.where(length2, length2, 1.0)
    residual = offset - np.clip(fraction, 0, 1)[..., None] * delta
    return np.min(np.linalg.norm(residual, axis=2), axis=1)


def box_distance(path, center, half):
    """Length inside the parked cart footprint and minimum centerline gap in XY.

    Clip entire segments against the two slabs. For disjoint segments the
    closest pair includes a path vertex or a corner of the rectangle.
    """
    p = path - center
    delta = np.diff(p, axis=0)
    lo = np.zeros(len(delta))
    hi = np.ones(len(delta))
    for a, v, radius in zip(p[:-1].T, delta.T, half):
        parallel = v == 0
        hi[parallel & (abs(a) > radius)] = -1
        enter = (-radius - a) / np.where(parallel, 1, v)
        leave = (radius - a) / np.where(parallel, 1, v)
        lo = np.where(parallel, lo, np.maximum(lo, np.minimum(enter, leave)))
        hi = np.where(parallel, hi, np.minimum(hi, np.maximum(enter, leave)))
    if np.any(lo <= hi):
        overlap = np.maximum(0, hi - lo) * np.linalg.norm(delta, axis=1)
        return float(overlap.sum()), 0.0
    corners = half * np.array([[-1, -1], [-1, 1], [1, 1], [1, -1]])
    vertices = np.linalg.norm(np.maximum(abs(p) - half, 0), axis=1)
    return 0.0, float(min(vertices.min(), point_to_path(corners, p).min()))
