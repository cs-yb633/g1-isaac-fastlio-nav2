"""Sparse, anchored pose graph with loop-only robust losses and outlier removal."""

import csv
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Sequence, Tuple

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import spsolve

from g1_nav_localization.icp_3d_logic import se2_to_matrix

from .keyframe_store import check_coordinates


@dataclass(frozen=True, eq=False)
class PoseEdge:
    """Pose of j expressed in i. Information is inverse covariance in this frame."""

    i: int
    j: int
    measurement: np.ndarray
    information: np.ndarray
    is_loop: bool = False


@dataclass(frozen=True)
class OptimizationResult:
    poses: np.ndarray
    accepted_loops: Tuple[PoseEdge, ...]
    rejected_loops: Tuple[PoseEdge, ...]
    converged: bool
    iterations: int


def _wrap(yaw):
    return np.arctan2(np.sin(yaw), np.cos(yaw))


def relative_pose(a, b) -> np.ndarray:
    """SE(2) inverse(a) * b for one pair or batches of [x, y, yaw] rows."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    dx, dy, dyaw = np.moveaxis(b - a, -1, 0)
    return np.stack((c * dx + s * dy, c * dy - s * dx, _wrap(dyaw)), axis=-1)


class SE2Model:
    """Geometry used by the dimension-independent sparse solver.

    A 6-DoF model supplies its own dof, residuals, Jacobian blocks, update
    (retraction) and gate. Each call works on a batch of edges or poses.
    """

    dof = 3

    @staticmethod
    def residuals(a, b, measurement):
        error = relative_pose(a, b) - measurement
        error[:, 2] = _wrap(error[:, 2])
        return error

    @staticmethod
    def jacobians(a, b):
        c, s = np.cos(a[:, 2]), np.sin(a[:, 2])
        local = relative_pose(a, b)
        right = np.zeros((len(a), 3, 3))
        right[:, 0, 0], right[:, 0, 1] = c, s
        right[:, 1, 0], right[:, 1, 1] = -s, c
        right[:, 2, 2] = 1.0
        left = -right
        left[:, 0, 2], left[:, 1, 2] = local[:, 1], -local[:, 0]
        return left, right

    @staticmethod
    def update(poses, delta):
        result = poses + delta
        result[:, 2] = _wrap(result[:, 2])
        return result

    @staticmethod
    def gate(error, position_limit, angle_limit):
        return ((np.hypot(error[:, 0], error[:, 1]) <= position_limit)
                & (np.abs(error[:, 2]) <= angle_limit))


def _loss(squared, loops, kernel, delta):
    """Return loss and derivative with respect to squared Mahalanobis error."""
    rho = squared.copy()
    weights = np.ones_like(squared)
    if kernel == "huber":
        tail = loops & (squared > delta**2)
        norm = np.sqrt(squared[tail])
        rho[tail] = 2.0 * delta * norm - delta**2
        weights[tail] = delta / norm
    else:
        # Revisit edges are sparse. Evaluate the loss and its derivative
        # together in scalar double precision, including single-edge fits.
        scale2 = delta * delta
        for k in np.flatnonzero(loops):
            ratio = float(squared[k]) / scale2
            rho[k] = scale2 * math.log1p(ratio)
            weights[k] = 1.0 / (1.0 + ratio)
    return float(np.sum(rho)), weights


def _solve(initial, indices, measurements, sqrt_info, loops, kernel, delta, limit, model):
    """IRLS with adaptive LM damping. Eliminate the anchor columns exactly."""
    poses = initial.copy()
    i, j = indices.T
    dof = model.dof
    row_ptr = np.arange(0, 2 * len(i) + 1, 2)

    def evaluate(x):
        error = model.residuals(x[i], x[j], measurements)
        whitened = np.einsum("nij,nj->ni", sqrt_info, error)
        cost, weights = _loss(np.sum(whitened**2, axis=1), loops, kernel, delta)
        return cost, whitened, np.sqrt(weights)

    cost, residual, scale = evaluate(poses)
    used = 0
    # A distant but valid revisit starts on the flat tail of Cauchy where IRLS
    # can stall. Warm-start from the convex Huber objective (graduated
    # non-convexity) and keep it only when it strictly lowers the Cauchy cost.
    if kernel == "cauchy" and limit > 1 and np.any(scale[loops] < 0.5):
        warm_limit = max(1, limit // 2)
        trial, _, warm_steps = _solve(
            initial, indices, measurements, sqrt_info, loops, "huber", delta, warm_limit, model,
        )
        trial_cost, trial_residual, trial_scale = evaluate(trial)
        if trial_cost < cost:
            poses = trial
            cost, residual, scale = trial_cost, trial_residual, trial_scale
            used = warm_steps
    damping = 1e-4
    eye = sparse.eye((len(poses) - 1) * dof, format="csc")
    for iteration in range(used, limit):
        if cost < 1e-18:
            return poses, True, iteration
        left, right = model.jacobians(poses[i], poses[j])
        blocks = np.stack((left, right), axis=1)
        weighted = (scale[:, None, None] * sqrt_info)[:, None] @ blocks
        jac = sparse.bsr_matrix(
            (weighted.reshape(-1, dof, dof), indices.ravel(), row_ptr),
            shape=(len(i) * dof, len(poses) * dof),
        ).tocsr()[:, dof:]
        gradient = jac.T @ (scale[:, None] * residual).ravel()
        if np.linalg.norm(gradient, ord=np.inf) < 1e-8:
            return poses, True, iteration
        # Jacobi column scaling equilibrates translation and yaw blocks so
        # Marquardt damping and sparse LU remain well-conditioned.
        col_norm = np.sqrt(np.maximum(np.asarray(jac.multiply(jac).sum(axis=0)).ravel(), 1e-12))
        inv_col = 1.0 / col_norm
        jac_scaled = jac @ sparse.diags(inv_col, format="csc")
        hessian = (jac_scaled.T @ jac_scaled).tocsc()
        grad_scaled = inv_col * gradient
        for _ in range(12):
            scaled_step = spsolve(
                hessian + damping * eye, -grad_scaled, permc_spec="MMD_AT_PLUS_A",
            )
            step = inv_col * scaled_step
            if not np.isfinite(step).all():
                raise ArithmeticError("Non-finite pose graph step")
            candidate = poses.copy()
            candidate[1:] = model.update(poses[1:], step.reshape(-1, dof))
            new_cost, new_residual, new_scale = evaluate(candidate)
            # At a stationary point roundoff can raise the objective by a few ulps.
            if (damping <= 1.0 and np.max(np.abs(step)) < 1e-7
                    and new_cost <= cost + 1e-12 * (1.0 + cost)):
                return poses, True, iteration + 1
            if new_cost <= cost:
                poses = candidate
                if cost - new_cost <= 1e-12 * (1.0 + cost) and (
                        damping <= 1.0 or np.max(np.abs(step)) < 1e-7):
                    return poses, True, iteration + 1
                cost, residual, scale = new_cost, new_residual, new_scale
                damping = max(damping / 3.0, 1e-12)
                break
            damping *= 10.0
        else:
            return poses, False, iteration + 1
    return poses, False, limit


def optimize_pose_graph(
    initial_poses,
    edges: Sequence[PoseEdge],
    *,
    kernel: str = "huber",
    robust_delta: float = 3.0,
    max_iterations: int = 40,
    max_loop_translation_m: float = 3.0,
    max_loop_yaw_rad: float = math.radians(35),
    max_final_translation_m: float = 0.35,
    max_final_yaw_rad: float = math.radians(10),
    model=SE2Model,
) -> OptimizationResult:
    """Optimize from odometry. All angles are radians, robust_delta is in sigma.

    Gate gross errors against the unmodified input trajectory, then refit from
    scratch after dropping loops that still disagree with the robust solution.
    Iterations count all fits. Odometry must connect all poses on its own.
    """
    initial = np.asarray(initial_poses, dtype=float)
    dof = model.dof
    if (initial.ndim != 2 or initial.shape[1] != dof or len(initial) == 0
            or not np.isfinite(initial).all()):
        raise ValueError(f"Expected finite, nonempty (N, {dof}) poses")
    limits = (robust_delta, max_loop_translation_m, max_loop_yaw_rad,
              max_final_translation_m, max_final_yaw_rad)
    if kernel not in ("huber", "cauchy") or not all(math.isfinite(v) and v > 0 for v in limits):
        raise ValueError("Use huber or cauchy and positive finite scales and gates")
    if not isinstance(max_iterations, int) or max_iterations < 1:
        raise ValueError("max_iterations must be a positive integer")
    if len(initial) == 1 and not edges:
        return OptimizationResult(initial.copy(), (), (), True, 0)

    indices = np.array([(e.i, e.j) for e in edges])
    if (indices.dtype.kind not in "iu" or np.any(indices < 0) or np.any(indices >= len(initial))
            or np.any(indices[:, 0] == indices[:, 1])):
        raise ValueError("Invalid or missing pose edge indices")
    i, j = indices.T
    loops = np.asarray([e.is_loop for e in edges], dtype=bool)
    adjacency = sparse.coo_matrix(
        (np.ones(np.sum(~loops)), (i[~loops], j[~loops])),
        shape=(len(initial), len(initial)),
    )
    if sparse.csgraph.connected_components(adjacency, directed=False, return_labels=False) != 1:
        raise ValueError("Disconnected odometry graph")
    measurements = np.asarray([e.measurement for e in edges], dtype=float)
    info = np.asarray([e.information for e in edges], dtype=float)
    if measurements.shape != (len(edges), dof) or not np.isfinite(measurements).all():
        raise ValueError("Invalid relative pose measurements")
    if (info.shape != (len(edges), dof, dof) or not np.isfinite(info).all()
            or not np.allclose(info, info.transpose(0, 2, 1))):
        raise ValueError("Invalid information matrices")
    try:
        sqrt_info = np.linalg.cholesky(info).transpose(0, 2, 1)
    except np.linalg.LinAlgError as exc:
        raise ValueError("Information matrices must be positive definite") from exc

    error = model.residuals(initial[i], initial[j], measurements)
    active = ~loops | model.gate(error, max_loop_translation_m, max_loop_yaw_rad)
    iterations = 0
    while True:
        poses, converged, steps = _solve(
            initial, indices[active], measurements[active], sqrt_info[active],
            loops[active], kernel, robust_delta, max_iterations, model,
        )
        iterations += steps
        error = model.residuals(poses[i], poses[j], measurements)
        bad = active & loops & ~model.gate(error, max_final_translation_m, max_final_yaw_rad)
        if not np.any(bad):
            break
        active[bad] = False
    accepted = tuple(edges[k] for k in np.flatnonzero(loops & active))
    rejected = tuple(edges[k] for k in np.flatnonzero(~active))
    return OptimizationResult(poses, accepted, rejected, converged, iterations)


def _check_poses(keyframes, optimized_poses):
    poses = np.asarray(optimized_poses, dtype=float)
    if poses.shape != (len(keyframes), 3) or not np.isfinite(poses).all():
        raise ValueError("Expected one finite SE(2) pose per keyframe")
    check_coordinates(poses[:, :2], "Optimized XY")
    return poses


def export_trajectory_csv(path: Path, keyframes, optimized_poses) -> None:
    """Export optimized XY/yaw and measured height/time for Nav2 raycasting."""
    poses = _check_poses(keyframes, optimized_poses)
    metadata = getattr(keyframes, "metadata", keyframes)
    with Path(path).open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(("x", "y", "z", "yaw", "stamp_sec"))
        for frame, (x, y, yaw) in zip(metadata, poses):
            writer.writerow((x, y, frame.z, yaw, frame.stamp_sec))


def _aggregate(keys, totals):
    """Keep sums and counts so partial voxels merge without centroid bias."""
    keys, group = np.unique(keys, axis=0, return_inverse=True)
    merged = np.column_stack([np.bincount(group.ravel(), row) for row in totals.T])
    return keys, merged


def rebuild_global_pcd(keyframes, optimized_poses, voxel_size: float = 0.05) -> np.ndarray:
    """Map gravity-aligned scans to world XYZ. Zero voxel size disables filtering."""
    poses = _check_poses(keyframes, optimized_poses)
    if not np.isfinite(voxel_size) or voxel_size < 0.0:
        raise ValueError("voxel_size must be finite and nonnegative")
    chunks = []
    levels = []
    count = 0
    for index, (x, y, yaw) in enumerate(poses):
        frame = keyframes[index]
        transform = se2_to_matrix(x, y, yaw, frame.z)
        points = np.asarray(frame.points, dtype=float)
        world = points @ transform[:3, :3].T + transform[:3, 3]
        # Validate before integer voxel conversion or averaging can hide an outlier.
        check_coordinates(world, f"Map XYZ at keyframe {index}")
        chunks.append(world)
        count += len(points)
        if not voxel_size or (count < 131072 and index + 1 < len(poses)):
            continue
        xyz = np.concatenate(chunks)
        chunks.clear()
        count = 0
        batch = _aggregate(np.floor(xyz / voxel_size).astype(np.int64),
                           np.column_stack((xyz, np.ones(len(xyz)))))
        # Pair similarly sized batches to avoid repeatedly sorting the entire map.
        level = 0
        while levels and levels[-1][0] == level:
            _, previous = levels.pop()
            batch = _aggregate(*(np.concatenate(pair) for pair in zip(previous, batch)))
            level += 1
        levels.append((level, batch))
    if not levels:
        return np.concatenate(chunks).astype(np.float32) if chunks else np.empty((0, 3), np.float32)
    _, batch = levels.pop()
    for _, previous in reversed(levels):
        batch = _aggregate(*(np.concatenate(pair) for pair in zip(previous, batch)))
    totals = batch[1]
    return (totals[:, :3] / totals[:, 3:]).astype(np.float32)
