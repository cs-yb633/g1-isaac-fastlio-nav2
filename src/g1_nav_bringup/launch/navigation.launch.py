"""One-command real-robot G1 localization + Nav2 point-to-point navigation bringup."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _build_localization_and_nav_nodes(context):
    share_dir = Path(get_package_share_directory("g1_nav_bringup"))
    nav2_params = str(share_dir / "config" / "nav2_params.yaml")
    slam_loc_params = str(share_dir / "config" / "slam_toolbox_localization.yaml")

    localization_mode = (
        LaunchConfiguration("localization_mode").perform(context).strip().lower()
    )
    map_yaml = LaunchConfiguration("map").perform(context).strip()
    slam_map = LaunchConfiguration("slam_map").perform(context).strip()
    use_cm = (
        LaunchConfiguration("use_collision_monitor").perform(context).strip().lower()
        in ("true", "1", "yes", "on")
    )

    actions = []

    if localization_mode == "amcl":
        if not map_yaml:
            raise RuntimeError(
                "localization_mode:=amcl requires map:=/path/to/map.yaml"
            )
        if not Path(map_yaml).is_file():
            raise RuntimeError(f"Map YAML file not found: {map_yaml}")
        actions.extend(
            [
                LogInfo(msg=f"Starting AMCL localization with map: {map_yaml}"),
                Node(
                    package="nav2_map_server",
                    executable="map_server",
                    name="map_server",
                    output="screen",
                    parameters=[nav2_params, {"yaml_filename": map_yaml}],
                ),
                Node(
                    package="nav2_amcl",
                    executable="amcl",
                    name="amcl",
                    output="screen",
                    parameters=[nav2_params],
                ),
                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_localization",
                    output="screen",
                    parameters=[
                        {
                            "use_sim_time": False,
                            "autostart": True,
                            "node_names": ["map_server", "amcl"],
                        }
                    ],
                ),
            ]
        )
    elif localization_mode == "slam_toolbox":
        if not slam_map:
            raise RuntimeError(
                "localization_mode:=slam_toolbox requires slam_map:=/path/to/slam_toolbox (without .posegraph)"
            )
        posegraph = Path(f"{slam_map}.posegraph")
        if not posegraph.is_file():
            raise RuntimeError(f"SLAM Toolbox posegraph file not found: {posegraph}")
        actions.extend(
            [
                LogInfo(msg=f"Starting SLAM Toolbox localization with posegraph: {posegraph}"),
                Node(
                    package="slam_toolbox",
                    executable="localization_slam_toolbox_node",
                    name="slam_toolbox",
                    output="screen",
                    parameters=[
                        slam_loc_params,
                        {"use_sim_time": False, "map_file_name": slam_map},
                    ],
                ),
            ]
        )
    else:
        raise RuntimeError(
            f"Unsupported localization_mode '{localization_mode}'. Choose 'amcl' or 'slam_toolbox'."
        )

    # Wire velocity pipeline:
    # controller/behaviors (/cmd_vel_nav) -> velocity_smoother -> [collision_monitor] -> /cmd_vel
    smoother_out_topic = "/cmd_vel_smoothed" if use_cm else "/cmd_vel"
    nav_lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
    ]

    actions.extend(
        [
            Node(
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                parameters=[nav2_params],
                remappings=[("cmd_vel", "/cmd_vel_nav")],
            ),
            Node(
                package="nav2_smoother",
                executable="smoother_server",
                name="smoother_server",
                output="screen",
                parameters=[nav2_params],
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=[nav2_params],
            ),
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                parameters=[nav2_params],
                remappings=[("cmd_vel", "/cmd_vel_nav")],
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=[nav2_params],
            ),
            Node(
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                parameters=[nav2_params],
            ),
            Node(
                package="nav2_velocity_smoother",
                executable="velocity_smoother",
                name="velocity_smoother",
                output="screen",
                parameters=[nav2_params],
                remappings=[
                    ("cmd_vel", "/cmd_vel_nav"),
                    ("cmd_vel_smoothed", smoother_out_topic),
                ],
            ),
        ]
    )

    if use_cm:
        nav_lifecycle_nodes.append("collision_monitor")
        actions.append(
            Node(
                package="nav2_collision_monitor",
                executable="collision_monitor",
                name="collision_monitor",
                output="screen",
                parameters=[nav2_params],
            )
        )

    actions.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[
                {
                    "use_sim_time": False,
                    "autostart": True,
                    "node_names": nav_lifecycle_nodes,
                }
            ],
        )
    )

    return actions


def generate_launch_description():
    share_dir = Path(get_package_share_directory("g1_nav_bringup"))
    sensing_launch = str(share_dir / "launch" / "sensing.launch.py")
    rviz_config = str(share_dir / "config" / "navigation.rviz")
    default_iface = os.environ.get("G1_NETWORK_INTERFACE", "enp6s0")

    arguments = [
        DeclareLaunchArgument(
            "localization_mode",
            default_value="amcl",
            description="Localization backend: amcl or slam_toolbox",
        ),
        DeclareLaunchArgument(
            "map",
            default_value="/workspace/maps/default/map.yaml",
            description="Full path to saved Nav2 map YAML (used when localization_mode:=amcl)",
        ),
        DeclareLaunchArgument(
            "slam_map",
            default_value="/workspace/maps/default/slam_toolbox",
            description="Prefix path to saved SLAM Toolbox posegraph (used when localization_mode:=slam_toolbox)",
        ),
        DeclareLaunchArgument(
            "extrinsic_profile",
            default_value="g1_29dof_rev_1_0_inverted",
            description="Mid-360 extrinsic profile (verify with g1_lidar_check)",
        ),
        DeclareLaunchArgument("use_collision_monitor", default_value="true"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("enable_executor", default_value="true"),
        DeclareLaunchArgument(
            "dry_run",
            default_value="true",
            description="Safety default: true prevents SDK init; set false + enable_motion:=true for live robot",
        ),
        DeclareLaunchArgument(
            "enable_motion",
            default_value="false",
            description="Explicit motion arming switch for real G1 execution",
        ),
        DeclareLaunchArgument("network_interface", default_value=default_iface),
        DeclareLaunchArgument("max_vx", default_value="0.30"),
        DeclareLaunchArgument("max_vy", default_value="0.0"),
        DeclareLaunchArgument("max_wz", default_value="0.50"),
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
            OpaqueFunction(function=_build_localization_and_nav_nodes),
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
                        "cmd_vel_topic": "/cmd_vel",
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
