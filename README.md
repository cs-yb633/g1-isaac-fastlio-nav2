# G1 Nav — Unitree G1 实机 3D/2D 建图与 Nav2 全向定点导航

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![Platform](https://img.shields.io/badge/Robot-Unitree%20G1%2029DoF-00A8E8)](https://www.unitree.com/g1)
[![LiDAR](https://img.shields.io/badge/LiDAR-Livox%20Mid--360-orange)](https://www.livoxtech.com/mid-360)
[![Tests](https://img.shields.io/badge/colcon%20test-58%20passed-brightgreen)](#验证与测试)

面向真实 **Unitree G1（29DoF Rev 1.0 + Livox Mid-360）** 的生产级 ROS 2 Humble 自主建图、3D 重定位与 Nav2 全向定点导航工程。

<p align="center">
  <img src="docs/media/g1_nav_v2_preview.gif" alt="Unitree G1 V2 3D FAST-LIO2 + STVL + MPPI Simulation Demo" width="880"/>
</p>

> 完整 1280×720 30fps 高清三维仿真演示视频：[docs/media/g1_nav_v2_3d_demo.mp4](docs/media/g1_nav_v2_3d_demo.mp4)（在 ROS 2 Humble 真实节点闭环驱动 + MuJoCo 3.7 Unitree G1 29-DoF 模型上渲染，零穿模校验通过）。

---

## 系统架构（V2 主力 3D 栈 + V1 轻量 2D 栈）

```text
                    Unitree G1 实机 (Mid-360 3D LiDAR + IMU + /dog_odom)
                                           │
         ┌─────────────────────────────────┴─────────────────────────────────┐
         ▼ (V2 主力 3D 栈 · 推荐)                                              ▼ (V1 轻量 2D 栈 · 快速回退)
  FAST-LIO2 (6-DoF LiDAR-IMU)                                          g1_odom_tf_node (/dog_odom 资格门校验)
         │                                                                   │
  g1_fastlio_odom_bridge ──► TF (odom -> base_footprint) + /odom             ├──► pointcloud_to_laserscan (/scan_raw)
         │                                                                   └──► g1_scan_filter (机身自过滤+去噪 -> /scan)
  g1_pointcloud_ground_filter ──► /g1/obstacle_cloud (3D 去地面/机身)                  │
         │                                                                   SLAM Toolbox (建图 / 定位) 或 AMCL
  g1_3d_localizer (3D ICP + 多航向重定位) ──► TF (map -> odom)                         │
         │                                                                           ▼
         └──────────────────────────► Nav2 规划与控制 ◄───────────────────────────────┘
                   V2: SmacPlanner2D + MPPI Omni (含横移 vy) + STVL 3D 时空体素避障
                   V1: Navfn A*      + Regulated Pure Pursuit (差速先转后走)
                                           │
                                  velocity_smoother
                                           │
                           collision_monitor (前方 0.45m 停障 / 0.85m 减速)
                                           │
                     g1_cmd_vel_executor (死区 / 非对称加减速 / 看门狗 / /g1/e_stop / FSM 500,801)
                                           │
                               Unitree G1 LocoClient (SetVelocity / StopMove)
```

---

## 工程模块一览

| ROS 2 包 | 职责与核心节点 |
|---|---|
| **`g1_nav_localization`** | **V2 3D 核心**：`g1_fastlio_odom_bridge`（FAST-LIO2 6-DoF 转平面 TF + `/odom`）、`g1_3d_localizer`（3D ICP 扫图配准与多航向重定位）、`g1_pointcloud_ground_filter`（去地面/天花板/G1机身输出 `/g1/obstacle_cloud` 给 STVL）、`g1_pcd_to_nav2_map`（3D PCD 投影干净 2D Nav2 地图） |
| **`g1_nav_adapter`** | `g1_odom_tf_node`（`/dog_odom` 启动资格门校验 + 平面 TF + `/odom`）、`g1_scan_filter`（机身自过滤 + 噪点剔除 + RELIABLE `/scan`）、`g1_lidar_check`（3 秒自动判定 Mid-360 倒装/正装）、`dog_odom_probe` / `dog_odom_analyze` |
| **`g1_nav_control`** | `g1_cmd_vel_executor`（多级安全门、死区、非对称加减速平滑、FSM 轮询缓存、`/g1/e_stop` 软急停、退出自动停机）、`g1_waypoint_nav`（实时采点 `save` / 设初始位姿 `set-initial` / 单点 `goto` / 多点巡航 `patrol`）、`g1_fsm_tool`（独立手动 FSM 切换工具） |
| **`g1_nav_bringup`** | V2 启动文件（`mapping_3d.launch.py`、`navigation_3d.launch.py`）、V1 启动文件（`sensing.launch.py`、`mapping.launch.py`、`navigation.launch.py`）、完整参数与 3D/2D RViz2 配置 |
| **`g1_nav_description`** | G1 29DoF Rev 1.0 导航坐标系描述 |

---

## 快速上手

详细实机操作 SOP 请见 **[实机建图与定点导航操作指南](docs/REAL_ROBOT_GUIDE.md)**。

```bash
# 1. 构建并进入隔离容器（Ubuntu 22.04 + ROS 2 Humble + CycloneDDS 0.10.x + FAST-LIO2 + STVL + MPPI）
docker compose build g1-nav
docker compose run --rm g1-nav bash

# 2. 编译并运行全部测试
colcon build --symlink-install && source install/setup.bash
colcon test && colcon test-result --verbose

# 3. 接机只读自检（网络 + 话题 + Mid-360 倒装/正装自动判定 + FSM 状态）
./scripts/check_g1.sh

# 4. V2 3D 建图与一键存图（同时生成 map_3d.pcd + map.yaml/.pgm）
./scripts/start_mapping_3d.sh my_lab --profile g1_29dof_rev_1_0_inverted
./scripts/save_map_3d.sh my_lab

# 5. V2 3D 定位 + STVL + MPPI 全向导航（先 dry-run 验证，确认无误再加 --live）
./scripts/start_navigation_3d.sh my_lab
./scripts/start_navigation_3d.sh my_lab --live

# 6. 实时采点、单点导航与多点巡航（任意时刻 ./scripts/e_stop.sh 一键软急停）
ros2 run g1_nav_control g1_waypoint_nav save dock
ros2 run g1_nav_control g1_waypoint_nav goto dock
ros2 run g1_nav_control g1_waypoint_nav patrol desk_a lab_bench dock --wait-sec 2.0
```

> 如需使用轻量 2D 栈（SLAM Toolbox + AMCL + Regulated Pure Pursuit），直接运行 `./scripts/start_mapping.sh`、`./scripts/save_map.sh` 与 `./scripts/start_navigation.sh` 即可无缝切换。

---

## 验证与测试

- **5 个 ROS 2 包全部编译与测试通过**：涵盖里程计数学分解、启动资格门、机身自过滤/去噪、Mid-360 朝向判定、二进制/ASCII PCD 读写、FAST-LIO2 坐标桥接、3D 地面/机身过滤、3D ICP 与多航向重定位、PCD 投影 2D 地图、速度限幅/死区/非对称加减速/看门狗、FSM 缓存、软急停与异常容错、航点持久化及全部 V1/V2 配置与 Launch 解析。
- **多节点 ROS 2 Humble 实时 DDS 联调 + MuJoCo 3D 零穿模仿真验证**：全链路节点实时闭环通过。

## 文档索引

- [实机建图与定点导航操作指南](docs/REAL_ROBOT_GUIDE.md)
- [依赖锁定（含 FAST-LIO2 / Livox-SDK2 / Unitree SDK）](docs/DEPENDENCY_LOCK.md)
- [Docker 环境使用说明](docs/USAGE.md)
- [架构说明](docs/ARCHITECTURE.md)
- [TF 树与约束](docs/TF_TREE.md)
- [手动 FSM 工具与安全约束](docs/SAFETY_FSM.md)
- [`/dog_odom` 只读记录与分析](docs/ODOMETRY_CHARACTERIZATION.md)
