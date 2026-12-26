"""Single-container simulation. The external driver owns /clock, /tf, /odom and /scan."""

import os
import socket
from pathlib import Path

from launch import LaunchDescription, LaunchService
from launch.actions import Shutdown
from launch_ros.actions import Node


def main():
    if (
        not Path("/.dockerenv").exists()
        or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
        or {name for _, name in socket.if_nameindex()} != {"lo"}
    ):
        raise SystemExit("Run in Docker with --network none and ROS_LOCALHOST_ONLY=1")
    params = str(Path(__file__).resolve().with_name("nav2_lab.yaml"))
    profiles = [params]
    scenario = os.environ.get("LAB_SCENARIO")
    if scenario in ("cart", "people"):
        profiles.append(
            str(Path(__file__).resolve().parents[1] / "avoidance/nav2.yaml")
        )
    if scenario == "people":
        profiles.append(
            str(Path(__file__).resolve().parents[1] / "pedestrians/nav2.yaml")
        )
    names, nodes = [], []

    def add(package, executable, *, remap=()):
        names.append(executable)
        nodes.append(
            Node(
                package=package,
                executable=executable,
                name=executable,
                parameters=[*profiles, {"use_sim_time": True}],
                remappings=list(remap),
                output="screen",
                on_exit=Shutdown(reason=executable + " exited"),
            )
        )

    cmd = [("cmd_vel", "/cmd_vel_nav")]
    add("nav2_map_server", "map_server")
    add("nav2_controller", "controller_server", remap=cmd)
    add("nav2_smoother", "smoother_server")
    add("nav2_planner", "planner_server")
    add("nav2_behaviors", "behavior_server", remap=cmd)
    add(
        "nav2_velocity_smoother",
        "velocity_smoother",
        remap=cmd + [("cmd_vel_smoothed", "/cmd_vel_smoothed")],
    )
    add("nav2_collision_monitor", "collision_monitor")
    # Bring up navigation only after the entire output chain is available.
    add("nav2_bt_navigator", "bt_navigator")

    nodes.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[dict(use_sim_time=True, autostart=True, node_names=names)],
            on_exit=Shutdown(reason="lifecycle manager exited"),
        )
    )
    launch = LaunchService(noninteractive=True)
    launch.include_launch_description(LaunchDescription(nodes))
    return launch.run()


if __name__ == "__main__":
    raise SystemExit(main())
