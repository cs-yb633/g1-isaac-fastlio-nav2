"""Sensor conventions, paired observations and the ROS-free 20 Hz replay."""

from dataclasses import dataclass, field
import math

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from g1_nav_adapter.odom_validation import ValidationRules, validate_odometry_fields
from g1_nav_adapter.scan_filter_logic import ScanFilterConfig, filter_scan_ranges
from g1_nav_adapter.startup_qualification import StartupQualification
from g1_nav_control.velocity_safety import (
    STOPPED, VelocityRamp, VelocityWatchdog, apply_deadband, safe_velocity,
)
from g1_nav_localization.fastlio_bridge_logic import (
    FastLioOdomBridge, compose_transform, invert_transform, quat_to_yaw, rpy_to_quat,
)
from g1_nav_localization.ground_filter_logic import GroundFilterConfig, filter_obstacle_cloud_xyz
from g1_nav_localization.health import LocalizationHealth
from g1_nav_localization.icp_3d_logic import (
    MapCloudIndex, global_yaw_relocalize, icp_register_3d, matrix_to_se2, se2_to_matrix,
)
from g1_nav_localization.pcd_io import load_pcd_xyz, voxel_downsample

from . import SRC
from .scenarios import DT

CONFIG = SRC / "g1_nav_bringup/config"
MAPPING = yaml.safe_load((CONFIG / "fast_lio_mid360.yaml").read_text())["/**"]["ros__parameters"]["mapping"]
PROFILE = yaml.safe_load((CONFIG / "g1_extrinsics.yaml").read_text())["profiles"]["g1_29dof_rev_1_0_inverted"]
XYZ = tuple(PROFILE[k] for k in ("x", "y", "z"))
RPY = tuple(PROFILE[k] for k in ("roll", "pitch", "yaw"))
CENTER_LIDAR = XYZ, rpy_to_quat(*RPY)
IMU_LIDAR = MAPPING["extrinsic_T"], Rotation.from_matrix(
    np.reshape(MAPPING["extrinsic_R"], (3, 3))).as_quat()
CENTER_IMU = compose_transform(*CENTER_LIDAR, *invert_transform(*IMU_LIDAR))
HEIGHT = 0.726


def sensor_poses(frame):
    """Synthesize dog odometry and camera_init -> body (IMU) from noisy center poses."""
    x, y, yaw = frame.odom
    center = (x, y, HEIGHT), rpy_to_quat(0., 0., yaw)
    return center, compose_transform(*center, *CENTER_IMU)


@dataclass
class Trace:
    # Only fresh, successful ICP solutions count. All keys are input frame indices.
    estimates: dict = field(default_factory=dict)
    degenerate: dict = field(default_factory=dict)
    odom: dict = field(default_factory=dict)
    dog: set = field(default_factory=set)
    scans: set = field(default_factory=set)
    clouds: set = field(default_factory=set)
    # (seconds, (vx, vy, wz), active interlock at receipt/emission).
    commands: list = field(default_factory=list)
    outputs: list = field(default_factory=list)
    estops: list = field(default_factory=list)
    held_violations: int = 0


def gate(state, scan_age, estop):
    """Independent oracle. Check actual inputs, never the executor's permission flag."""
    if estop:
        return "estop"
    if state == "LOST":
        return "lost"
    if scan_age > 350_000_000:
        return "scan_timeout"
    if scan_age < 0 or state not in ("TRACKING", "DEGRADED"):
        return "unavailable"
    return ""


class OfflineControl:
    """Model callback scheduling. The real callback implementation runs in live mode."""

    def __init__(self, trace):
        self.trace = trace
        self.ramp = VelocityRamp()
        self.watchdog = VelocityWatchdog(0.35)
        self.estop = False

    def tick(self, t, command, estop, status, scan_age):
        reason = gate(status["state"], scan_age, estop)
        permitted = (not estop and status["localized"] and status["tf_valid"]
                     and 0 <= scan_age <= 350_000_000)
        if self.estop != estop:
            self.trace.estops.append((t, estop))
            self.estop = estop
        if command is not None and permitted:
            vel = safe_velocity(*command, max_vx=0.30, max_vy=0.20, max_wz=0.50)
            if vel is not None:
                self.watchdog.accept(apply_deadband(vel), t)
        if not permitted or self.watchdog.check(t):
            self.watchdog.force_stop()
            if self.ramp.current != STOPPED:
                self.ramp.reset()
                self.trace.outputs.append((t, (0., 0., 0.), reason if not permitted else "watchdog"))
        elif not self.watchdog.desired.is_zero or not self.ramp.current.is_zero:
            v = self.ramp.step(self.watchdog.desired, DT / 2)
            self.trace.outputs.append((t, (v.vx, v.vy, v.wz), reason))
        if command is not None:
            self.trace.commands.append((t, command, reason))


def offline(scenario, pcd):
    trace = Trace()
    control = OfflineControl(trace)
    index = MapCloudIndex(voxel_downsample(load_pcd_xyz(pcd), 0.15))
    bridge = FastLioOdomBridge(
        base_to_lidar_xyz=XYZ, base_to_lidar_rpy=RPY,
        imu_to_lidar_xyz=IMU_LIDAR[0], imu_to_lidar_rotation=MAPPING["extrinsic_R"],
    )
    health = LocalizationHealth(0.5, 0.35, 1.5)
    qualification = StartupQualification()
    scan_config = ScanFilterConfig(min_range=0.20)
    scan_stamp = odom_stamp = 0
    previous = None
    initial = scenario.initial_pose
    map_odom = np.eye(4)
    for i, frame in enumerate(scenario.frames):
        stamp = 1_000_000_000 + round(frame.t * 1e9)
        center, imu = sensor_poses(frame)
        valid = validate_odometry_fields(
            frame_id="odom", child_frame_id="robot_center", stamp_ns=stamp,
            position=center[0], quaternion=center[1], linear_velocity=(0., 0., 0.),
            angular_velocity=(0., 0., 0.), rules=ValidationRules(), previous_valid_stamp_ns=previous,
        ).valid
        if valid:
            previous = stamp
        if qualification.observe(valid)[0]:
            trace.dog.add(i)
        bridged = bridge.update(stamp * 1e-9, *imu)
        if bridged:
            odom_stamp = stamp
            pos, quat = bridged[0]
            trace.odom[i] = (pos[0], pos[1], quat_to_yaw(quat))
        if frame.scan is not None:
            filtered = filter_scan_ranges(
                frame.scan, -math.pi, 2 * math.pi / len(frame.scan), scan_config)
            if np.isfinite(filtered).any() and not np.isfinite(np.take(filtered, [30, 270, 450])).any():
                trace.scans.add(i)
                scan_stamp = stamp
        if frame.cloud is not None and bridged:
            pts = filter_obstacle_cloud_xyz(frame.cloud, GroundFilterConfig())
            if len(pts) and len(pts) < len(frame.cloud) and np.min(pts[:, 2]) >= 0.14:
                trace.clouds.add(i)
            scan = voxel_downsample(pts, 0.15)
            health.scan = stamp
            odom_base = se2_to_matrix(*trace.odom[i])
            if initial is not None:
                fit = global_yaw_relocalize(scan, index, *initial)
            else:
                fit = icp_register_3d(scan, index, map_odom @ odom_base)
            health.failed = fit.reject_reason
            if fit.converged:
                # Match the localizer's map->odom smoothing, including angle wrap.
                old = np.asarray(matrix_to_se2(map_odom))
                delta = np.asarray(matrix_to_se2(fit.transform_4x4 @ np.linalg.inv(odom_base))) - old
                delta[2] = math.remainder(delta[2], 2 * math.pi)
                map_odom = se2_to_matrix(*(old + delta * (0.35 if health.success else 1.0)))
                initial = None
                health.success = stamp
                trace.estimates[i] = matrix_to_se2(map_odom @ odom_base)
                trace.degenerate[i] = fit.degenerate
        for step in range(2):
            now = stamp + step * 50_000_000
            control.tick(frame.t + step * DT / 2, None if step else frame.cmd, frame.estop,
                         health.status(now, odom_stamp), now - scan_stamp)
    return trace
