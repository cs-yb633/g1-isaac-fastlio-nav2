"""Point-to-Plane 3D ICP with Zhang-Singh degeneracy detection, strict RMSE, and 360 deg relocalization."""

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class IcpResult:
    transform_4x4: np.ndarray
    inlier_ratio: float
    rmse_m: float
    iterations: int
    converged: bool
    degenerate: bool = False
    condition_number: float = 1.0
    min_eigenvalue: float = 0.0
    reject_reason: str = ""


def se2_to_matrix(x: float, y: float, yaw: float, z: float = 0.0) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.eye(4, dtype=np.float64)
    T[0, 0], T[0, 1], T[0, 3] = c, -s, x
    T[1, 0], T[1, 1], T[1, 3] = s, c, y
    T[2, 3] = z
    return T


def matrix_to_se2(T: np.ndarray) -> Tuple[float, float, float]:
    yaw = math.atan2(float(T[1, 0]), float(T[0, 0]))
    return float(T[0, 3]), float(T[1, 3]), yaw


class MapCloudIndex:
    """Nearest-neighbor index with precomputed planar surface normals for Point-to-Plane ICP."""

    def __init__(self, map_points: np.ndarray) -> None:
        self.points = np.asarray(map_points, dtype=np.float64).reshape(-1, 3)
        self._kdtree = None
        self.normals_2d: Optional[np.ndarray] = None
        if len(self.points) > 0:
            try:
                from scipy.spatial import cKDTree
                self._kdtree = cKDTree(self.points)
            except ImportError:
                self._kdtree = None
            self.normals_2d = self._estimate_planar_normals()

    def _estimate_planar_normals(self) -> np.ndarray:
        """Estimate horizontal (nx, ny) wall normals from local 2D neighborhood PCA."""
        n = len(self.points)
        normals = np.zeros((n, 2), dtype=np.float64)
        if n < 6:
            return normals
        k = min(8, n)
        if self._kdtree is not None:
            _, idxs = self._kdtree.query(self.points, k=k)
        else:
            idxs = np.empty((n, k), dtype=np.int64)
            chunk = 256
            for start in range(0, n, chunk):
                end = min(n, start + chunk)
                diff = self.points[start:end, None, :] - self.points[None, :, :]
                d2 = np.sum(diff * diff, axis=2)
                idxs[start:end] = np.argpartition(d2, k - 1, axis=1)[:, :k]

        nbrs = self.points[idxs][:, :, :2]
        centered = nbrs - np.mean(nbrs, axis=1, keepdims=True)
        cxx = np.sum(centered[:, :, 0] ** 2, axis=1)
        cxy = np.sum(centered[:, :, 0] * centered[:, :, 1], axis=1)
        cyy = np.sum(centered[:, :, 1] ** 2, axis=1)
        trace = cxx + cyy
        det_term = np.sqrt(np.maximum(0.0, (cxx - cyy) ** 2 + 4.0 * cxy * cxy))
        lam_min = 0.5 * (trace - det_term)
        vx = cxy
        vy = lam_min - cxx
        alt = (np.abs(vx) + np.abs(vy)) < 1e-12
        vx = np.where(alt, lam_min - cyy, vx)
        vy = np.where(alt, cxy, vy)
        norm = np.hypot(vx, vy)
        valid = (norm > 1e-9) & (det_term > 1e-6 * np.maximum(trace, 1e-9))
        normals[valid, 0] = vx[valid] / norm[valid]
        normals[valid, 1] = vy[valid] / norm[valid]
        return normals

    def query(self, query_pts: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        q = np.asarray(query_pts, dtype=np.float64).reshape(-1, 3)
        if len(self.points) == 0 or len(q) == 0:
            return np.zeros((0,), dtype=np.float64), np.zeros((0,), dtype=np.int64)
        if self._kdtree is not None:
            dists, idxs = self._kdtree.query(q, k=1)
            return dists, idxs
        n = len(q)
        dists = np.empty(n, dtype=np.float64)
        idxs = np.empty(n, dtype=np.int64)
        chunk = 256
        for start in range(0, n, chunk):
            end = min(n, start + chunk)
            diff = q[start:end, None, :] - self.points[None, :, :]
            d2 = np.sum(diff * diff, axis=2)
            bi = np.argmin(d2, axis=1)
            idxs[start:end] = bi
            dists[start:end] = np.sqrt(d2[np.arange(end - start), bi])
        return dists, idxs


def _analyze_translation_degeneracy(
    H_trans: np.ndarray,
    *,
    min_eigenvalue_thresh: float,
    max_condition_number: float,
) -> Tuple[bool, float, float, np.ndarray]:
    """Return (is_degenerate, min_eig, condition_number, principal_eigenvector_2d)."""
    eigvals, eigvecs = np.linalg.eigh(H_trans)
    eig_min = float(max(0.0, eigvals[0]))
    eig_max = float(max(0.0, eigvals[1]))
    cond = eig_max / max(eig_min, 1e-9) if eig_max > 0.0 else float("inf")
    is_deg = (eig_min < min_eigenvalue_thresh) or (cond > max_condition_number)
    return is_deg, eig_min, cond, eigvecs[:, 1]


def icp_register_3d(
    source_pts: np.ndarray,
    map_index: MapCloudIndex,
    init_transform: Optional[np.ndarray] = None,
    *,
    max_correspondence_dist: float = 0.80,
    max_iterations: int = 35,
    tolerance: float = 1e-5,
    planar_only: bool = True,
    min_inlier_ratio: float = 0.35,
    max_rmse_m: float = 0.15,
    min_eigenvalue: float = 5.0,
    max_condition_number: float = 35.0,
    project_degenerate_updates: bool = True,
) -> IcpResult:
    """Register a 3D scan against a prior 3D map using Point-to-Plane Gauss-Newton SE(2) ICP.

    Includes:
      - Strict RMSE ceiling (``max_rmse_m``) and inlier-ratio gate.
      - Translational Hessian eigenvalue degeneracy detection (e.g. featureless corridors).
      - Zhang & Singh solution remapping: in degenerate corridors, updates are projected
        onto the well-constrained perpendicular wall normal so longitudinal pose does not drift.
    """
    src = np.asarray(source_pts, dtype=np.float64).reshape(-1, 3)
    T = (
        np.eye(4, dtype=np.float64)
        if init_transform is None
        else np.array(init_transform, dtype=np.float64, copy=True)
    )
    if len(src) < 10 or len(map_index.points) < 10:
        return IcpResult(T, 0.0, float("inf"), 0, False, True, float("inf"), 0.0, "insufficient_points")

    prev_rmse = float("inf")
    inlier_ratio = 0.0
    rmse = float("inf")
    iters = 0
    is_degenerate = False
    last_cond = 1.0
    last_min_eig = 0.0

    for it in range(1, max_iterations + 1):
        iters = it
        transformed = (src @ T[:3, :3].T) + T[:3, 3]
        dists, idxs = map_index.query(transformed)
        eff_dist = max_correspondence_dist if prev_rmse > 0.12 else max(0.25, 0.45 * max_correspondence_dist)
        mask = dists <= eff_dist
        n_inliers = int(np.sum(mask))
        inlier_ratio = n_inliers / float(len(src))
        if n_inliers < 8:
            return IcpResult(T, inlier_ratio, float("inf"), iters, False, True, float("inf"), 0.0, "too_few_inliers")

        p = transformed[mask]
        q = map_index.points[idxs[mask]]
        rmse = float(np.sqrt(np.mean(dists[mask] ** 2)))

        if planar_only and map_index.normals_2d is not None:
            n2 = map_index.normals_2d[idxs[mask]]
            n_ok = np.hypot(n2[:, 0], n2[:, 1]) > 0.5
            if int(np.sum(n_ok)) >= 8:
                pn = p[n_ok, :2]
                qn = q[n_ok, :2]
                nn = n2[n_ok]
                r = np.sum(nn * (pn - qn), axis=1)
                J = np.column_stack([
                    nn[:, 0],
                    nn[:, 1],
                    -nn[:, 0] * pn[:, 1] + nn[:, 1] * pn[:, 0],
                ])
                huber = 0.15
                abs_r = np.abs(r)
                w = np.where(abs_r <= huber, 1.0, huber / np.maximum(abs_r, 1e-9))
                H_raw = (J.T * w) @ J
                is_degenerate, last_min_eig, last_cond, v_constrained = _analyze_translation_degeneracy(
                    H_raw[:2, :2],
                    min_eigenvalue_thresh=min_eigenvalue,
                    max_condition_number=max_condition_number,
                )
                H = H_raw + np.diag([1e-3, 1e-3, 1e-3])
                g = (J.T * w) @ r
                step = -np.linalg.solve(H, g)
                dx, dy, dth = float(step[0]), float(step[1]), float(step[2])
                if is_degenerate and project_degenerate_updates:
                    # Remap translation strictly onto well-constrained normal direction (Zhang & Singh)
                    proj = dx * float(v_constrained[0]) + dy * float(v_constrained[1])
                    dx = proj * float(v_constrained[0])
                    dy = proj * float(v_constrained[1])
                dth = max(-0.25, min(0.25, dth))
                T = se2_to_matrix(dx, dy, dth) @ T
                if math.hypot(dx, dy) < tolerance and abs(dth) < tolerance:
                    break
                prev_rmse = rmse
                continue

        # Fallback SVD step (for full 3D or clouds without planar normals)
        pm = np.mean(p, axis=0)
        qm = np.mean(q, axis=0)
        H3 = (p - pm).T @ (q - qm)
        U, _, Vt = np.linalg.svd(H3)
        R3 = Vt.T @ U.T
        if np.linalg.det(R3) < 0:
            Vt[-1, :] *= -1
            R3 = Vt.T @ U.T
        t3 = qm - R3 @ pm
        dT = np.eye(4, dtype=np.float64)
        dT[:3, :3] = R3
        dT[:3, 3] = t3
        T = dT @ T
        if abs(prev_rmse - rmse) < tolerance:
            break
        prev_rmse = rmse

    # Recompute final correspondence quality after the final update
    final_pts = (src @ T[:3, :3].T) + T[:3, 3]
    final_dists, _ = map_index.query(final_pts)
    final_mask = final_dists <= max_correspondence_dist
    n_final = int(np.sum(final_mask))
    inlier_ratio = n_final / float(len(src))
    rmse = float(np.sqrt(np.mean(final_dists[final_mask] ** 2))) if n_final > 0 else float("inf")

    reject_reason = ""
    if inlier_ratio < min_inlier_ratio:
        reject_reason = "low_inlier_ratio"
    elif not math.isfinite(rmse) or rmse > max_rmse_m:
        reject_reason = "rmse_exceeds_limit"

    converged = reject_reason == ""
    return IcpResult(
        transform_4x4=T,
        inlier_ratio=inlier_ratio,
        rmse_m=rmse,
        iterations=iters,
        converged=converged,
        degenerate=is_degenerate,
        condition_number=last_cond,
        min_eigenvalue=last_min_eig,
        reject_reason=reject_reason,
    )


def global_yaw_relocalize(
    source_pts: np.ndarray,
    map_index: MapCloudIndex,
    approx_x: float,
    approx_y: float,
    approx_yaw: float = 0.0,
    *,
    yaw_search_offsets_deg: Sequence[float] = (
        -180.0, -150.0, -120.0, -90.0, -60.0, -30.0,
        0.0, 30.0, 60.0, 90.0, 120.0, 150.0,
    ),
    max_correspondence_dist: float = 1.2,
    max_rmse_m: float = 0.18,
    min_inlier_ratio: float = 0.35,
    top_k_refine: int = 3,
) -> IcpResult:
    """Two-stage 360-degree coarse-to-fine relocalization around an approximate (x, y).

    Stage 1: Fast coarse score over all 12 yaw hypotheses (30 deg spacing across full 360 deg).
    Stage 2: Full Point-to-Plane Gauss-Newton ICP refinement on the top-K candidates.
    """
    src = np.asarray(source_pts, dtype=np.float64).reshape(-1, 3)
    if len(src) < 10 or len(map_index.points) < 10:
        return IcpResult(se2_to_matrix(approx_x, approx_y, approx_yaw), 0.0, float("inf"), 0, False, True, float("inf"), 0.0, "insufficient_points")

    # Stage 1: Fast coarse scoring using downsampled subset
    coarse_src = src[:: max(1, len(src) // 180)]
    scored = []
    for deg in yaw_search_offsets_deg:
        init_T = se2_to_matrix(approx_x, approx_y, approx_yaw + math.radians(deg))
        tpts = (coarse_src @ init_T[:3, :3].T) + init_T[:3, 3]
        dists, _ = map_index.query(tpts)
        mask = dists <= max_correspondence_dist
        inliers = float(np.mean(mask))
        rmse = float(np.sqrt(np.mean(dists[mask] ** 2))) if np.any(mask) else 10.0
        score = inliers - 0.6 * rmse
        scored.append((score, init_T))

    scored.sort(key=lambda item: item[0], reverse=True)

    # Stage 2: Full Point-to-Plane refinement on top-K hypotheses
    best: Optional[IcpResult] = None
    for _, init_T in scored[: max(1, top_k_refine)]:
        res = icp_register_3d(
            src,
            map_index,
            init_T,
            max_correspondence_dist=max_correspondence_dist,
            max_iterations=40,
            planar_only=True,
            min_inlier_ratio=min_inlier_ratio,
            max_rmse_m=max_rmse_m,
        )
        if best is None:
            best = res
        else:
            # Prefer converged results, then higher (inlier_ratio - 2 * rmse)
            best_key = (1 if best.converged else 0, best.inlier_ratio - 2.0 * min(best.rmse_m, 10.0))
            res_key = (1 if res.converged else 0, res.inlier_ratio - 2.0 * min(res.rmse_m, 10.0))
            if res_key > best_key:
                best = res
    assert best is not None
    return best
