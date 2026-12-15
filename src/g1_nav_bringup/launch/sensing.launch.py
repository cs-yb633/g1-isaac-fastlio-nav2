"""Real-robot G1 sensing bringup: /dog_odom TF + /odom, Mid-360 TF, and filtered /scan."""

import math
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _resolve_sensor_tf_actions(context):
    share_dir = Path(get_package_share_directory("g1_nav_bringup"))
    extrinsics_path = share_dir / "config" / "g1_extrinsics.yaml"
    profiles = (
        yaml.safe_load(extrinsics_path.read_text(encoding="utf-8")) or {}
    ).get("profiles", {})

    profile = LaunchConfiguration("extrinsic_profile").perform(context).strip()
    publish_flag = LaunchConfiguration("publish_sensor_tf").perform(context).strip().lower()

    if publish_flag in ("false", "0", "no", "off") or profile == "disabled":
        return [
            LogInfo(
                msg=(
                    "WARNING: Sensor TF publication is disabled. /scan cannot be produced "
                    "until extrinsic_profile or explicit sensor_* parameters are enabled."
                )
            )
        ]

    if profile == "custom":
        required = (
            "sensor_parent_frame",
            "sensor_x",
            "sensor_y",
            "sensor_z",
            "sensor_roll",
            "sensor_pitch",
            "sensor_yaw",
        )
        values = {name: LaunchConfiguration(name).perform(context) for name in required}
        missing = [name for name, val in values.items() if not val.strip()]
        if missing:
            raise RuntimeError(
                "extrinsic_profile:=custom requires explicit values for: "
                + ", ".join(missing)
            )
        parent_frame = values["sensor_parent_frame"].strip()
        if parent_frame.startswith("/") or parent_frame == "livox_frame":
            raise RuntimeError(
                "sensor_parent_frame must be a distinct TF frame without a leading '/'"
            )
        nums = {}
        for name in required[1:]:
            val = float(values[name])
            if not math.isfinite(val):
                raise RuntimeError(f"{name} must be finite")
            nums[name] = str(val)
        child_frame = "livox_frame"
        x, y, z = nums["sensor_x"], nums["sensor_y"], nums["sensor_z"]
        roll, pitch, yaw = nums["sensor_roll"], nums["sensor_pitch"], nums["sensor_yaw"]
    else:
        if profile not in profiles:
            raise RuntimeError(
                f"Unknown extrinsic_profile '{profile}'. "
                f"Valid profiles: {sorted(list(profiles.keys()) + ['custom', 'disabled'])}"
            )
        cfg = profiles[profile]
        parent_frame = str(cfg["parent_frame"])
        child_frame = str(cfg.get("child_frame", "livox_frame"))
        x, y, z = str(cfg["x"]), str(cfg["y"]), str(cfg["z"])
        roll, pitch, yaw = str(cfg["roll"]), str(cfg["pitch"]), str(cfg["yaw"])

    return [
        LogInfo(
            msg=(
                f"Publishing static LiDAR TF ({profile}): "
                f"{parent_frame} -> {child_frame} "
                f"xyz=({x}, {y}, {z}) rpy=({roll}, {pitch}, {yaw})"
            )
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="g1_livox_static_tf",
            arguments=[
                "--x", x,
                "--y", y,
                "--z", z,
                "--roll", roll,
                "--pitch", pitch,
                "--yaw", yaw,
                "--frame-id", parent_frame,
                "--child-frame-id", child_frame,
            ],
        ),
    ]


def generate_launch_description():
    share_dir = Path(get_package_share_directory("g1_nav_bringup"))
    pc_config = str(share_dir / "config" / "pointcloud_to_laserscan.yaml")
    filter_config = str(share_dir / "config" / "g1_scan_filter.yaml")

    arguments = [
        DeclareLaunchArgument(
            "extrinsic_profile",
            default_value="g1_29dof_rev_1_0_inverted",
            description=(
                "Mid-360 extrinsic profile: g1_29dof_rev_1_0_inverted, "
                "g1_29dof_rev_1_0_upright, custom, or disabled"
            ),
        ),
        DeclareLaunchArgument(
            "publish_sensor_tf",
            default_value="true",
            description="Set false to disable sensor TF publication (read-only Gate 2 mode)",
        ),
        DeclareLaunchArgument("sensor_parent_frame", default_value=""),
        DeclareLaunchArgument("sensor_x", default_value=""),
        DeclareLaunchArgument("sensor_y", default_value=""),
        DeclareLaunchArgument("sensor_z", default_value=""),
        DeclareLaunchArgument("sensor_roll", default_value=""),
        DeclareLaunchArgument("sensor_pitch", default_value=""),
        DeclareLaunchArgument("sensor_yaw", default_value=""),
        DeclareLaunchArgument("odom_topic", default_value="/dog_odom"),
        DeclareLaunchArgument("cloud_topic", default_value="/utlidar/cloud_livox_mid360"),
    ]

    return LaunchDescription(
        arguments
        + [
            OpaqueFunction(function=_resolve_sensor_tf_actions),
            Node(
                package="g1_nav_adapter",
                executable="g1_odom_tf_node",
                name="g1_odom_tf",
                output="screen",
                parameters=[
                    {
                        "odom_topic": LaunchConfiguration("odom_topic"),
                        "publish_planar_odom": True,
                        "planar_odom_topic": "/odom",
                    }
                ],
            ),
            Node(
                package="pointcloud_to_laserscan",
                executable="pointcloud_to_laserscan_node",
                name="pointcloud_to_laserscan",
                output="screen",
                parameters=[pc_config],
                remappings=[
                    ("cloud_in", LaunchConfiguration("cloud_topic")),
                    ("scan", "/scan_raw"),
                ],
            ),
            Node(
                package="g1_nav_adapter",
                executable="g1_scan_filter",
                name="g1_scan_filter",
                output="screen",
                parameters=[filter_config],
            ),
        ]
    )
