"""V2 Flagship Real-Robot Bringup: FAST-LIO2 + 3D ICP Localizer + STVL 3D + MPPI Omni Nav2."""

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


def _build_v2_nav_nodes(context):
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

    map_yaml = LaunchConfiguration("map").perform(context).strip()
    pcd_map = LaunchConfiguration("pcd_map").perform(context).strip()
    odom_source = LaunchConfiguration("odom_source").perform(context).strip().lower()
    use_cm = (
        LaunchConfiguration("use_collision_monitor").perform(context).strip().lower()
        in ("true", "1", "yes", "on")
    )

    if not use_cm and context.launch_configurations.get("enable_motion", "false").lower() in ("true", "1", "yes", "on"):
        raise RuntimeError("3D motion requires Collision Monitor")
    if not Path(map_yaml).is_file():
        raise RuntimeError(f"2D Nav2 map YAML not found: {map_yaml}")
    if not Path(pcd_map).is_file():
        raise RuntimeError(f"3D PCD map not found: {pcd_map}")

    nav2_params = str(share_dir / "config" / "nav2_mppi_stvl_params.yaml")
    fastlio_cfg = str(share_dir / "config" / "fast_lio_mid360.yaml")
    pc_cfg = str(share_dir / "config" / "pointcloud_to_laserscan.yaml")
    sf_cfg = str(share_dir / "config" / "g1_scan_filter.yaml")

    actions = [
        LogInfo(
            msg=(
                f"Starting V2 3D Navigation: odom_source={odom_source}, "
                f"pcd_map={pcd_map}, map_2d={map_yaml}, profile={profile}"
            )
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
    ]

    if odom_source == "fast_lio":
        actions.extend([
            Node(
                package="fast_lio",
                executable="fastlio_mapping",
                name="fastlio_mapping",
                output="screen",
                parameters=[fastlio_cfg, {"use_sim_time": False, "pcd_save.pcd_save_en": False}],
            ),
            Node(
                package="g1_nav_localization",
                executable="g1_fastlio_odom_bridge",
                name="g1_fastlio_odom_bridge",
                output="screen",
                parameters=[
                    fastlio_cfg,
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
        ])
    elif odom_source == "dog_odom":
        actions.append(
            Node(
                package="g1_nav_adapter",
                executable="g1_odom_tf_node",
                name="g1_odom_tf",
                output="screen",
                parameters=[{"publish_planar_odom": True, "planar_odom_topic": "/odom"}],
            )
        )
    else:
        raise RuntimeError(f"Unsupported odom_source '{odom_source}'; choose fast_lio or dog_odom")

    # 3D Obstacle Cloud (STVL) + 2D Scan (Global Costmap / Collision Monitor) + 3D ICP Localizer
    actions.extend([
        Node(
            package="g1_nav_localization",
            executable="g1_pointcloud_ground_filter",
            name="g1_pointcloud_ground_filter",
            output="screen",
            parameters=[
                {
                    "input_topic": "/utlidar/cloud_livox_mid360",
                    "output_topic": "/g1/obstacle_cloud",
                }
            ],
        ),
        Node(
            package="pointcloud_to_laserscan",
            executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan",
            output="screen",
            parameters=[pc_cfg],
            remappings=[("cloud_in", "/utlidar/cloud_livox_mid360"), ("scan", "/scan_raw")],
        ),
        Node(
            package="g1_nav_adapter",
            executable="g1_scan_filter",
            name="g1_scan_filter",
            output="screen",
            parameters=[sf_cfg],
        ),
        Node(
            package="g1_nav_localization",
            executable="g1_3d_localizer",
            name="g1_3d_localizer",
            output="screen",
            parameters=[
                {
                    "pcd_path": pcd_map,
                    "scan_cloud_topic": "/g1/obstacle_cloud",
                }
            ],
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[nav2_params, {"yaml_filename": map_yaml}],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_map",
            output="screen",
            parameters=[{"use_sim_time": False, "autostart": True, "node_names": ["map_server"]}],
        ),
    ])

    smoother_out = "/cmd_vel_smoothed" if use_cm else "/cmd_vel"
    nav_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
    ]

    actions.extend([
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
            remappings=[("cmd_vel", "/cmd_vel_nav"), ("cmd_vel_smoothed", smoother_out)],
        ),
    ])

    if use_cm:
        nav_nodes.append("collision_monitor")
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
            parameters=[{"use_sim_time": False, "autostart": True, "node_names": nav_nodes}],
        )
    )
    return actions


def generate_launch_description():
    share_dir = Path(get_package_share_directory("g1_nav_bringup"))
    rviz_config = str(share_dir / "config" / "navigation_3d.rviz")
    default_iface = os.environ.get("G1_NETWORK_INTERFACE", "enp6s0")

    arguments = [
        DeclareLaunchArgument("map", default_value="/workspace/maps/default/map.yaml"),
        DeclareLaunchArgument("pcd_map", default_value="/workspace/maps/default/map_3d.pcd"),
        DeclareLaunchArgument(
            "odom_source",
            default_value="fast_lio",
            description="Odometry source: fast_lio (V2 3D LiDAR-IMU) or dog_odom (Unitree legged odom)",
        ),
        DeclareLaunchArgument("extrinsic_profile", default_value="g1_29dof_rev_1_0_inverted"),
        DeclareLaunchArgument("use_collision_monitor", default_value="true"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("enable_executor", default_value="true"),
        DeclareLaunchArgument("dry_run", default_value="true"),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        DeclareLaunchArgument("network_interface", default_value=default_iface),
        DeclareLaunchArgument("max_vx", default_value="0.35"),
        DeclareLaunchArgument("max_vy", default_value="0.14"),
        DeclareLaunchArgument("max_wz", default_value="0.55"),
    ]

    return LaunchDescription(
        arguments
        + [
            OpaqueFunction(function=_build_v2_nav_nodes),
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
                        "require_localization": True,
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
