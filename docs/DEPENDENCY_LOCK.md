# 依赖锁定

所有上游仓库均固定到明确 commit SHA，保证跨机器、跨时间构建完全可复现。

| 依赖 | 固定值 | 上游 |
|---|---|---|
| ROS 基础镜像（amd64） | `ros:humble-ros-base-jammy@sha256:2a7ca548c7f0f87bc6393ee161dea3283e1c6fa280916f8944b1afadde2d26ec` | https://hub.docker.com/_/ros |
| Unitree ROS 2 | `668d1ec5a05d1c38d3306bdca7d59f2ba3581a88` | https://github.com/unitreerobotics/unitree_ros2 |
| CycloneDDS 0.10.x | `5041f3560c088c99e5088b2b8520b69169621196` | https://github.com/eclipse-cyclonedds/cyclonedds |
| Unitree SDK2 Python | `65691c8a8bc53b98d3976dba4dbf9d5d20b2e7f5` | https://github.com/unitreerobotics/unitree_sdk2_python |
| CycloneDDS Python | `0.10.2` | https://pypi.org/project/cyclonedds/0.10.2/ |
| Livox-SDK2 | `c0796f04c143143899c87a773d9f6b7136453c0b` | https://github.com/Livox-SDK/Livox-SDK2 |
| livox_ros_driver2 | `21445540f0d100dc86a7e6df312dd70bbdb4afdf` | https://github.com/Livox-SDK/livox_ros_driver2 |
| FAST-LIO2 (ROS 2) | `cc3c9e8b1469b33b8072764d6db2348ed6dc597f` | https://github.com/hku-mars/FAST_LIO |
| Nav2 + MPPI + STVL + Collision Monitor | ROS 2 Humble Jammy apt 官方二进制包 | https://docs.nav2.org/ |
| ROS 2 发行版 | Humble / Ubuntu 22.04 Jammy | https://docs.ros.org/en/humble/ |
