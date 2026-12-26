"""Shared incremental loop detection, pose graph construction and map export."""

from collections import Counter
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from g1_nav_localization.icp_3d_logic import (
    MapCloudIndex, icp_register_3d, matrix_to_se2, se2_to_matrix,
)
from g1_nav_localization.pcd_io import save_pcd_xyz

from .keyframe_store import Keyframe, KeyframeStore
from .pose_graph_optimizer import (
    PoseEdge, export_trajectory_csv, optimize_pose_graph, rebuild_global_pcd, relative_pose,
)
from .scan_context import ScanContextIndex


@dataclass(frozen=True)
class PgoConfig:
    min_keyframe_gap: int = 15
    top_k: int = 3
    max_range: float = 40.0
    min_z: float = -2.0
    max_z: float = 4.0
    min_score: float = 0.50
    max_correspondence_dist: float = 0.60
    max_rmse_m: float = 0.12
    min_inlier_ratio: float = 0.60
    min_eigenvalue: float = 5.0
    max_condition_number: float = 35.0
    max_loop_translation_m: float = 3.0
    max_loop_yaw_rad: float = math.radians(35)
    # Independent one-sigma errors per edge, in metres and radians.
    odom_xy_sigma_m: float = 0.04
    odom_yaw_sigma_rad: float = 0.0002
    loop_xy_sigma_m: float = 0.04
    loop_yaw_sigma_rad: float = 0.005
    kernel: str = "huber"
    voxel_size: float = 0.05

    @property
    def odom_information(self):
        return np.diag(np.power([self.odom_xy_sigma_m] * 2 + [self.odom_yaw_sigma_rad], -2.))

    @property
    def loop_information(self):
        return np.diag(np.power([self.loop_xy_sigma_m] * 2 + [self.loop_yaw_sigma_rad], -2.))

    def __post_init__(self):
        if self.kernel not in ("huber", "cauchy"):
            raise ValueError("kernel must be huber or cauchy")
        for name, value in asdict(self).items():
            if name == "kernel":
                continue
            if not math.isfinite(value) or (name not in ("min_z", "max_z") and value <= 0):
                raise ValueError(f"Invalid {name}: {value}")
        if self.max_z <= self.min_z or self.min_inlier_ratio > 1 or self.min_score > 1:
            raise ValueError("Invalid height, inlier ratio or Scan Context score limits")


def verify_loop(reference, current, yaw_rad, prediction, config):
    """Fit current points to the reference frame, returning (measurement, reason).

    A revisit can have large odometry drift. Try co-location first, then the
    odometry offset for views with a real baseline. Keep the Scan Context yaw.
    """
    index = MapCloudIndex(reference.points)
    offsets = [(0.0, 0.0)]
    if np.linalg.norm(prediction[:2]) > 0.1:
        offsets.append(prediction[:2])
    for x, y in offsets:
        result = icp_register_3d(
            current.points, index,
            se2_to_matrix(x, y, yaw_rad, z=current.z - reference.z),
            planar_only=True,
            max_correspondence_dist=config.max_correspondence_dist,
            min_inlier_ratio=config.min_inlier_ratio,
            max_rmse_m=config.max_rmse_m,
            min_eigenvalue=config.min_eigenvalue,
            max_condition_number=config.max_condition_number,
        )
        if not result.converged:
            reason = result.reject_reason or "icp_failed"
        elif (result.degenerate or result.min_eigenvalue < config.min_eigenvalue
              or result.condition_number > config.max_condition_number):
            # A fallback SVD fit with no usable wall normals also fails this gate.
            reason = "degenerate"
        elif not np.isfinite(result.transform_4x4).all():
            reason = "invalid_fit"
        else:
            measurement = np.asarray(matrix_to_se2(result.transform_4x4))
            delta = relative_pose(prediction, measurement)
            if (np.linalg.norm(delta[:2]) <= config.max_loop_translation_m
                    and abs(delta[2]) <= config.max_loop_yaw_rad):
                return measurement, ""
            reason = "odom_inconsistent"
    return None, reason


def _loop_errors(poses, loops):
    """Translation and wrapped heading RMSE over the same retained edges."""
    if not loops:
        return None
    errors = np.array([
        relative_pose(edge.measurement, relative_pose(poses[edge.i], poses[edge.j]))
        for edge in loops
    ])
    mse = np.mean(errors ** 2, axis=0)
    return {"translation_rmse_m": math.sqrt(mse[0] + mse[1]), "yaw_rmse_rad": math.sqrt(mse[2])}


class LoopClosureBackend:
    """Single-writer graph. Process the on-disk keyframes in recording order."""

    def __init__(self, store: KeyframeStore, config: PgoConfig):
        self.store = store
        self.config = config
        self._index = ScanContextIndex(
            min_keyframe_gap=config.min_keyframe_gap, max_range=config.max_range,
            min_z=config.min_z, max_z=config.max_z,
        )
        self._edges = []
        self._rejections = Counter()
        self._verified = 0
        self._processed = 0
        self._solution = None

    def process(self, frame: Keyframe) -> bool:
        """Add one odometry factor and at most one independent revisit per scan."""
        j = self._processed
        metadata = self.store.metadata
        if j:
            odom = relative_pose(metadata[j - 1].pose, frame.pose)
            self._edges.append(PoseEdge(j - 1, j, odom, self.config.odom_information))
        self._processed += 1
        matches = self._index.query_and_add(j, frame.points, top_k=self.config.top_k)
        for match in matches:
            if match.score < self.config.min_score:
                self._rejections["low_score"] += 1
                continue
            i = match.keyframe_id
            prediction = relative_pose(metadata[i].pose, frame.pose)
            measurement, reason = verify_loop(
                self.store[i], frame, match.yaw_rad, prediction, self.config,
            )
            if measurement is None:
                self._rejections[reason] += 1
                continue
            information = self.config.loop_information
            self._edges.append(PoseEdge(i, j, measurement, information, is_loop=True))
            self._verified += 1
            return True
        return False

    def optimize(self):
        if not self._processed:
            raise ValueError("No keyframes to optimize")
        if len(self.store) != self._processed:
            raise ValueError("Not all keyframes were processed")
        result = optimize_pose_graph(
            self.store.poses, self._edges, kernel=self.config.kernel,
            max_loop_translation_m=self.config.max_loop_translation_m,
            max_loop_yaw_rad=self.config.max_loop_yaw_rad,
        )
        if not result.converged:
            raise RuntimeError(f"PGO did not converge in {result.iterations} iterations")
        self._solution = result
        return result.poses

    def path_poses(self):
        """Continue from the last optimized pose using the raw odometry increments."""
        raw = self.store.poses
        if self._solution is None:
            return raw
        poses = self._solution.poses
        n = len(poses)
        if n == len(raw):
            return poses
        angle = poses[-1, 2] - raw[n - 1, 2]
        rotation = se2_to_matrix(0., 0., angle)[:2, :2]
        tail = raw[n:].copy()
        tail[:, :2] = (tail[:, :2] - raw[n - 1, :2]) @ rotation.T + poses[-1, :2]
        tail[:, 2] += angle
        return np.vstack((poses, tail))

    def status(self):
        rejected = self._rejections.copy()
        if self._solution is not None and self._solution.rejected_loops:
            rejected["graph_outlier"] = len(self._solution.rejected_loops)
        return {
            "keyframes": self._processed,
            "verified_loops": self._verified,
            "accepted_loops": len(self._solution.accepted_loops) if self._solution else 0,
            "rejected_loops": sum(rejected.values()),
            "rejection_reasons": dict(rejected),
        }

    def snapshot(self):
        """Solve and capture an immutable prefix. Disk export can run concurrently."""
        poses = self.optimize()
        loops = self._solution.accepted_loops
        report = {
            **self.status(),
            "iterations": self._solution.iterations,
            "converged": bool(self._solution.converged),
            "before": _loop_errors(self.store.poses, loops),
            "after": _loop_errors(poses, loops),
            "config": asdict(self.config),
        }
        return MapSnapshot(self.store.snapshot(), poses, self.config.voxel_size, report)


@dataclass(frozen=True)
class MapSnapshot:
    store: KeyframeStore
    poses: np.ndarray
    voxel_size: float
    metrics: dict

    def save(self, output_dir: Path):
        points = rebuild_global_pcd(self.store, self.poses, self.voxel_size)
        report = {**self.metrics, "map_points": len(points)}
        output_dir.mkdir(parents=True, exist_ok=True)
        # Stage all artifacts before replacing any previous save. Publish the report last.
        with TemporaryDirectory(dir=output_dir) as staging:
            tmp = Path(staging)
            save_pcd_xyz(tmp / "map_3d_pgo.pcd", points)
            export_trajectory_csv(tmp / "trajectory_pgo.csv", self.store, self.poses)
            (tmp / "pgo_report.json").write_text(
                json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8",
            )
            for name in ("map_3d_pgo.pcd", "trajectory_pgo.csv", "pgo_report.json"):
                (tmp / name).replace(output_dir / name)
        return report
