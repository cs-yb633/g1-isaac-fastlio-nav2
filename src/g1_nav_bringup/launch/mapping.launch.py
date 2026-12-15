"""One-command real-robot G1 online 2D SLAM mapping bringup (SLAM Toolbox)."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_dir = Path(get_package_share_directory("g1_nav_bringup"))
    sensing_launch = str(share_dir / "launch" / "sensing.launch.py")
    slam_params = str(share_dir / "config" / "slam_toolbox_mapping.yaml")
    rviz_config = str(share_dir / "config" / "mapping.rviz")
    default_iface = os.environ.get("G1_NETWORK_INTERFACE", "enp6s0")

    arguments = [
        DeclareLaunchArgument(
            "extrinsic_profile",
            default_value="g1_29dof_rev_1_0_inverted",
            description="Mid-360 extrinsic profile (verify with g1_lidar_check)",
        ),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "enable_executor",
            default_value="false",
            description="Launch guarded g1_cmd_vel_executor for keyboard teleop mapping",
        ),
        DeclareLaunchArgument("dry_run", default_value="true"),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        DeclareLaunchArgument("network_interface", default_value=default_iface),
        DeclareLaunchArgument("max_vx", default_value="0.25"),
        DeclareLaunchArgument("max_vy", default_value="0.0"),
        DeclareLaunchArgument("max_wz", default_value="0.45"),
    ]

    return LaunchDescription(
        arguments
        + [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(sensing_launch),
                launch_arguments={
                    "extrinsic_profile": LaunchConfiguration("extrinsic_profile"),
                }.items(),
            ),
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                output="screen",
                parameters=[slam_params, {"use_sim_time": False}],
            ),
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
