"""V2 Real-Robot 3D SLAM Mapping Bringup: FAST-LIO2 + 3D Obstacle Filter + Optional Executor."""

import os
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _build_3d_mapping_nodes(context):
    share_dir = Path(get_package_share_directory("g1_nav_bringup"))
    extrinsics = (
        yaml.safe_load((share_dir / "config" / "g1_extrinsics.yaml").read_text(encoding="utf-8")) or {}
    ).get("profiles", {})
    profile = LaunchConfiguration("extrinsic_profile").perform(context).strip()
    if profile not in extrinsics:
        raise RuntimeError(
            f"Unknown extrinsic_profile '{profile}'. Valid: {sorted(extrinsics.keys())}"
        )
    ext = extrinsics[profile]
    invert_roll = abs(float(ext["roll"])) > 1.5
    fastlio_cfg = str(share_dir / "config" / "fast_lio_mid360.yaml")
    pc_cfg = str(share_dir / "config" / "pointcloud_to_laserscan.yaml")
    sf_cfg = str(share_dir / "config" / "g1_scan_filter.yaml")
    pcd_out = LaunchConfiguration("pcd_output_path").perform(context).strip()

    return [
        LogInfo(msg=f"Starting V2 3D FAST-LIO2 mapping (profile={profile}, pcd_out={pcd_out})"),
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="fastlio_mapping",
            output="screen",
            parameters=[
                fastlio_cfg,
                {
                    "use_sim_time": False,
                    "map_file_path": pcd_out,
                },
            ],
        ),
        Node(
            package="g1_nav_localization",
            executable="g1_fastlio_odom_bridge",
            name="g1_fastlio_odom_bridge",
            output="screen",
            parameters=[
                {
                    "sensor_x": float(ext["x"]),
                    "sensor_y": float(ext["y"]),
                    "sensor_z": float(ext["z"]),
                    "sensor_roll": float(ext["roll"]),
                    "sensor_pitch": float(ext["pitch"]),
                    "sensor_yaw": float(ext["yaw"]),
                }
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="g1_livox_static_tf",
            arguments=[
                "--x", str(ext["x"]),
                "--y", str(ext["y"]),
                "--z", str(ext["z"]),
                "--roll", str(ext["roll"]),
                "--pitch", str(ext["pitch"]),
                "--yaw", str(ext["yaw"]),
                "--frame-id", str(ext["parent_frame"]),
                "--child-frame-id", str(ext.get("child_frame", "livox_frame")),
            ],
        ),
        Node(
            package="g1_nav_localization",
            executable="g1_pointcloud_ground_filter",
            name="g1_pointcloud_ground_filter",
            output="screen",
            parameters=[
                {
                    "input_topic": "/utlidar/cloud_livox_mid360",
                    "output_topic": "/g1/obstacle_cloud",
                    "invert_roll_pi": invert_roll,
                    "pitch_rad": float(ext["pitch"]),
                }
            ],
        ),
        Node(
            package="pointcloud_to_laserscan",
            executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan",
            output="screen",
            parameters=[pc_cfg],
            remappings=[
                ("cloud_in", "/utlidar/cloud_livox_mid360"),
                ("scan", "/scan_raw"),
            ],
        ),
        Node(
            package="g1_nav_adapter",
            executable="g1_scan_filter",
            name="g1_scan_filter",
            output="screen",
            parameters=[sf_cfg],
        ),
    ]


def generate_launch_description():
    share_dir = Path(get_package_share_directory("g1_nav_bringup"))
    rviz_config = str(share_dir / "config" / "mapping_3d.rviz")
    default_iface = os.environ.get("G1_NETWORK_INTERFACE", "enp6s0")

    arguments = [
        DeclareLaunchArgument("extrinsic_profile", default_value="g1_29dof_rev_1_0_inverted"),
        DeclareLaunchArgument("pcd_output_path", default_value="/workspace/maps/default/map_3d.pcd"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("enable_executor", default_value="false"),
        DeclareLaunchArgument("dry_run", default_value="true"),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        DeclareLaunchArgument("network_interface", default_value=default_iface),
        DeclareLaunchArgument("max_vx", default_value="0.25"),
        DeclareLaunchArgument("max_vy", default_value="0.10"),
        DeclareLaunchArgument("max_wz", default_value="0.45"),
    ]

    return LaunchDescription(
        arguments
        + [
            OpaqueFunction(function=_build_3d_mapping_nodes),
            Node(
                package="g1_nav_control",
                executable="g1_cmd_vel_executor",
                name="g1_cmd_vel_executor",
                output="screen",
                condition=IfCondition(LaunchConfiguration("enable_executor")),
                parameters=[
                    {
                        "dry_run": ParameterValue(LaunchConfiguration("dry_run"), value_type=bool),
                        "enable_motion": ParameterValue(LaunchConfiguration("enable_motion"), value_type=bool),
                        "network_interface": LaunchConfiguration("network_interface"),
                        "max_vx": ParameterValue(LaunchConfiguration("max_vx"), value_type=float),
                        "max_vy": ParameterValue(LaunchConfiguration("max_vy"), value_type=float),
                        "max_wz": ParameterValue(LaunchConfiguration("max_wz"), value_type=float),
                    }
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                condition=IfCondition(LaunchConfiguration("use_rviz")),
                arguments=["-d", rviz_config],
            ),
        ]
    )
