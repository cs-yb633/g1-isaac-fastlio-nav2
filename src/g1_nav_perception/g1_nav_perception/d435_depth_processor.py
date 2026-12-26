"""D435 depth geometry and filtering. All distances are in metres."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


# Unitree G1 29DoF Rev 1.0 fixed joint, torso_link <- d435_link.
D435_XYZ = (0.0576235, 0.01753, 0.42987)
D435_RPY = (0.0, 0.8307767239493009, 0.0)


def d435_transform(xyz=D435_XYZ, rpy=D435_RPY, optical=False) -> np.ndarray:
    """Return torso_link <- camera, with optional co-located optical axes."""
    xyz, rpy = np.asarray(xyz, dtype=float), np.asarray(rpy, dtype=float)
    if any(v.shape != (3,) or not np.isfinite(v).all() for v in (xyz, rpy)):
        raise ValueError("expected three finite values in each of xyz and rpy")
    transform = np.eye(4)
    rotation = Rotation.from_euler("xyz", rpy).as_matrix()
    if optical:
        # Optical (right, down, forward) to link (forward, left, up).
        rotation = rotation @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    transform[:3, :3] = rotation
    transform[:3, 3] = xyz
    return transform


def image_to_xyz(image, camera_info, stride=1) -> np.ndarray:
    """Back-project a rectified Image into its optical frame using matching CameraInfo."""
    if not isinstance(stride, int) or stride < 1:
        raise ValueError("pixel stride must be a positive integer")
    width, height = image.width, image.height
    if width < 1 or height < 1 or (width, height) != (camera_info.width, camera_info.height):
        raise ValueError("depth image and calibration must match in size")
    if image.encoding not in ("16UC1", "32FC1"):
        raise ValueError("expected 16UC1 (mm) or 32FC1 (m)")
    units_mm = image.encoding == "16UC1"
    dtype = np.dtype((">" if image.is_bigendian else "<") + ("u2" if units_mm else "f4"))
    if image.step < width * dtype.itemsize or len(image.data) != height * image.step:
        raise ValueError("invalid depth image row step or data size")

    # Rectified images use P. Some simulation publishers only populate K.
    projection = np.asarray(camera_info.p, dtype=float)
    if np.any(projection):
        fx, fy, cx, cy, tx, ty = projection[[0, 5, 2, 6, 3, 7]]
    else:
        fx, fy, cx, cy = np.asarray(camera_info.k, dtype=float)[[0, 4, 2, 5]]
        tx = ty = 0.0
    if not np.isfinite([fx, fy, cx, cy, tx, ty]).all() or fx <= 0 or fy <= 0:
        raise ValueError("invalid depth camera intrinsics")

    depth = np.ndarray(
        (height, width), dtype=dtype, buffer=image.data, strides=(image.step, dtype.itemsize)
    )[::stride, ::stride]
    v, u = np.nonzero(np.isfinite(depth) & (depth > 0))
    z = depth[v, u].astype(float)
    if units_mm:
        z *= 0.001
    x = ((u * stride - cx) * z - tx) / fx
    y = ((v * stride - cy) * z - ty) / fy
    return np.column_stack((x, y, z))


@dataclass(frozen=True)
class DepthConfig:
    voxel_size: float = 0.025
    outlier_radius: float = 0.07
    min_neighbors: int = 2
    max_range: float = 3.0
    foot_x: float = 0.26
    foot_y: float = 0.22
    body_x: float = 0.24
    body_y: float = 0.36

    def __post_init__(self):
        sizes = (self.voxel_size, self.outlier_radius, self.max_range,
                 self.foot_x, self.foot_y, self.body_x, self.body_y)
        if not np.isfinite(sizes).all() or min(sizes) <= 0:
            raise ValueError("depth filter dimensions must be positive and finite")
        if not isinstance(self.min_neighbors, int) or self.min_neighbors < 0:
            raise ValueError("min_neighbors must be a non-negative integer")


def filter_points(points, config=DepthConfig(), *, foot_z=None) -> np.ndarray:
    """Filter base_footprint XYZ, retaining both ground and below-ground returns."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    x, y, z = points.T
    # Moving on a ramp shifts the feet relative to the planar TF origin.
    # Keep the actual observations in base_footprint for publication.
    if foot_z is not None:
        if not np.isfinite(foot_z):
            raise ValueError("Invalid foot height")
        z = z - foot_z
    # Separate foot and upper-body half-extents leave the 0.30 m band visible.
    feet = (np.abs(x) <= config.foot_x) & (np.abs(y) <= config.foot_y) & (z <= 0.22)
    body = (np.abs(x) <= config.body_x) & (np.abs(y) <= config.body_y) & (z > 0.22)
    in_range = x * x + y * y + z * z <= config.max_range ** 2
    points = points[in_range & ~feet & ~body]
    if not len(points):
        return points

    # One real observation per voxel. Repeats of the same flying pixel cannot
    # count towards the number of neighbours for the radius filter.
    voxels = np.floor(points / config.voxel_size).astype(np.int64)
    voxels -= voxels.min(axis=0)
    keys = np.ravel_multi_index(voxels.T, voxels.max(axis=0) + 1)
    _, first = np.unique(keys, return_index=True)
    points = points[first]
    if config.min_neighbors:
        counts = cKDTree(points).query_ball_point(
            points, config.outlier_radius, return_length=True
        )
        # query_ball_point counts the query point itself.
        points = points[counts > config.min_neighbors]
    return points
