<h1 align="center">G1 Nav</h1>

<p align="center">
  <b>Unitree G1 · LiDAR–inertial mapping &amp; autonomous navigation</b><br>
  用 FAST-LIO2 建图，让 Nav2 带着 G1 避让行人、绕开障碍、走到目标点。
</p>

<p align="center">
  <a href="https://github.com/cs-yb633/g1-isaac-fastlio-nav2/actions/workflows/ci.yml"><img alt="G1 navigation CI" src="https://github.com/cs-yb633/g1-isaac-fastlio-nav2/actions/workflows/ci.yml/badge.svg?branch=main"></a>
  <a href="https://docs.ros.org/en/humble/"><img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros"></a>
  <a href="https://www.unitree.com/g1"><img alt="Unitree G1 29 DoF" src="https://img.shields.io/badge/Unitree_G1-29_DoF-087E8B"></a>
  <a href="https://www.livoxtech.com/mid-360"><img alt="Livox Mid-360" src="https://img.shields.io/badge/Livox-Mid--360-E37730"></a>
</p>

<p align="center">
  <a href="src/g1_nav_slam_backend/demo/lab/full/pedestrians/README.md">行人横穿</a> ·
  <a href="src/g1_nav_slam_backend/demo/lab/full/avoidance/README.md">推车绕行</a> ·
  <a href="src/g1_nav_slam_backend/demo/lab/full/README.md">建图与导航</a> ·
  <a href="#快速开始">快速开始</a> ·
  <a href="docs/REAL_ROBOT_GUIDE.md">实机指南</a> ·
  <a href="#开发文档">开发文档</a>
</p>

<p align="center">
  <a href="https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/docs/media/g1_pedestrians.mp4"><img src="docs/media/g1_pedestrians.gif" width="864" alt="实验室仿真中，三名行人来回横穿路线，G1 先后停下让行，路面清空后继续走到绿色目标圈。"></a>
  <br>
  <b>三人横穿，G1 停下让行再出发</b> · MuJoCo 仿真 · Blender Cycles 渲染 · 2× 预览<br>
  <a href="https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/docs/media/g1_pedestrians.mp4">▶ 原速视频 · 28 秒</a> ·
  <a href="src/g1_nav_slam_backend/demo/lab/full/pedestrians/README.md">复跑步骤与测试边界</a> ·
  <a href="src/g1_nav_slam_backend/demo/lab/full/pedestrians/results/demo.json">逐帧验收</a>
</p>

三名行人按各自的节奏走一个来回。只给 Nav2 **一个终点**，途中没有人工暂停或再次下发目标。地面蓝色线条为 Nav2 规划路径，橙黄色线条为 G1 定位轨迹，绿色圆环为目标点（沿用原始 MuJoCo 仿真轨迹，由 Blender Cycles 渲染）。

| 横穿初始路线 | 停让后恢复前进 | 人与 G1 最小间隙 | 从规划到成功回执 |
| :---: | :---: | :---: | :---: |
| **6 次** | **3 次** | **18.3 cm** | **26.4 s** |

这组往返测试连续三次到达。另一次[更密集的连续折返测试](src/g1_nav_slam_backend/demo/lab/full/pedestrians/results/stress.json)中，行人的右手碰到了 G1 左腕。本页演示均为仿真，行走使用宇树官方 [SDK2 LocoClient](https://github.com/unitreerobotics/unitree_sdk2_python/blob/65691c8a8bc53b98d3976dba4dbf9d5d20b2e7f5/unitree_sdk2py/g1/loco/g1_loco_client.py)，传输端在仿真进程内模拟。

## 推车挡路时，G1 如何绕行

<p align="center">
  <a href="https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/docs/media/g1_cart.mp4"><img src="docs/media/g1_cart.gif" width="864" alt="MuJoCo 实验室仿真中，橙色推车移入 G1 的路线。Nav2 重规划，G1 从右侧绕过推车并到达绿色目标圈。"></a>
  <br>
  <b>推车挡路，G1 自主绕行</b> · MuJoCo 仿真 · 2× 预览<br>
  <a href="https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/docs/media/g1_cart.mp4">▶ 原速视频 · 28 秒</a> ·
  <a href="src/g1_nav_slam_backend/demo/lab/full/avoidance/results/avoidance.json">查看验收数据</a> ·
  <a href="src/g1_nav_slam_backend/demo/lab/full/avoidance/results/repeat.json">独立复跑</a>
</p>

G1 出发后，橙色推车从侧面移入通道，停在建图时空着的位置。白色虚线是最初的路线，蓝线是 Nav2 当前的规划，黄线是 G1 的定位轨迹。左上角显示在线激光扫描，橙色车形用于回放标注。

| 原路线穿过车位的长度 | 全身与车体最小间隙 | 回执时骨盆距目标 | Nav2 回执 |
| :---: | :---: | :---: | :---: |
| **66.5 cm** | **53.7 cm** | **5.63 cm** | **SUCCEEDED** |

逐步回放了 7,280 个物理步，未发现推车接触或跌倒。

## 更多演示

| 实验室建图与四点导航 | V2 全向导航 |
| :---: | :---: |
| [![FAST-LIO2 建图与回环优化](docs/media/lab_mapping.jpg)](https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/src/g1_nav_slam_backend/demo/lab/full/media/g1_lab_full.mp4) | [![G1 在走廊中全向导航](docs/media/v2_navigation.jpg)](https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/docs/media/g1_nav_v2_3d_demo.mp4) |
| FAST-LIO2 生成 3D 点云，接受 2 条回环，导出栅格后依次到达 4 个目标。 | 用 STVL 表示三维障碍，MPPI Omni 控制前进、横移与转向。 |
| [▶ 完整视频](https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/src/g1_nav_slam_backend/demo/lab/full/media/g1_lab_full.mp4) · [建图与定位指标](src/g1_nav_slam_backend/demo/lab/full/results/metrics.json) | [▶ 完整视频](https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/docs/media/g1_nav_v2_3d_demo.mp4) · [参数配置](src/g1_nav_bringup/config/nav2_mppi_stvl_params.yaml) |

## 快速开始

在仓库根目录构建 [ROS 2 Humble 容器](docs/USAGE.md)。以下命令只做编译和测试，限制 ROS 通信到本机。

```bash
docker compose build g1-nav
docker compose run --rm -e ROS_LOCALHOST_ONLY=1 g1-nav bash -ec '
  source /opt/ros/humble/setup.bash
  colcon build --symlink-install
  source install/setup.bash
  colcon test --return-code-on-test-failure
  colcon test-result --verbose
'
```

- **复现首页演示**　按照[仿真环境说明](src/g1_nav_slam_backend/demo/lab/full/README.md#复跑)准备实验室场景、G1 网格、步态权重和 FAST-LIO2 工作区。先生成地图，再用[行人场景](src/g1_nav_slam_backend/demo/lab/full/pedestrians/README.md#复跑)或[推车场景](src/g1_nav_slam_backend/demo/lab/full/avoidance/README.md#复跑)复用同一张地图。外部场景和权重需另行准备。
- **连接 G1**　先按[实机指南](docs/REAL_ROBOT_GUIDE.md)核对网卡、雷达安装方向、坐标系和运动状态，再运行 `./scripts/check_g1.sh`。导航脚本默认使用 `dry_run`。仿真结果不能替代实机制动与避障测试。

## 如何选择导航配置

| 应用 | 建图与定位 | 规划与控制 |
| --- | --- | --- |
| [首页实验室仿真](src/g1_nav_slam_backend/demo/lab/full/navstart/nav2_lab.yaml) | FAST-LIO2、回环优化、3D ICP、实时点云投影 | NavFn A*、Regulated Pure Pursuit、激光代价地图 |
| [V2 三维导航](src/g1_nav_bringup/launch/navigation_3d.launch.py) | FAST-LIO2、3D ICP、地面过滤 | SmacPlanner2D、MPPI Omni、STVL |
| [V1 二维导航](src/g1_nav_bringup/launch/navigation.launch.py) | 里程计、SLAM Toolbox 或 AMCL | NavFn、Regulated Pure Pursuit |

<details>
<summary><b>查看建图、存图和导航命令</b></summary>

在完成接机检查的容器内执行。下面以倒装 Mid-360 为例。建图期间在另一个已加载工作区的终端保存地图，结束建图后再启动导航检查。

```bash
./scripts/start_mapping_3d.sh my_lab --profile g1_29dof_rev_1_0_inverted
./scripts/save_map_3d.sh my_lab
./scripts/start_navigation_3d.sh my_lab
```

二维流程使用 `start_mapping.sh`、`save_map.sh` 和 `start_navigation.sh`。定点保存、单点导航、多点巡航和软急停的操作顺序见[实机指南](docs/REAL_ROBOT_GUIDE.md)。

</details>

## 开发文档

| 模块 | 入口 |
| --- | --- |
| 架构与标定 | [系统架构](docs/ARCHITECTURE.md) · [TF 树](docs/TF_TREE.md) · [G1 描述](src/g1_nav_description) · [里程计](docs/ODOMETRY_CHARACTERIZATION.md) |
| 感知与建图 | [传感器适配](src/g1_nav_adapter) · [D435 融合](docs/PERCEPTION_D435_FUSION.md) · [回环与位姿图](docs/PGO_BACKEND.md) · [三维定位](src/g1_nav_localization) |
| 导航与控制 | [启动与配置](src/g1_nav_bringup) · [运动控制](src/g1_nav_control) · [FSM 与急停](docs/SAFETY_FSM.md) · [任务监管](docs/MISSION_SUPERVISOR.md) |
| 测试与部署 | [基准与 CI](docs/BENCHMARK_AND_CI.md) · [依赖版本](docs/DEPENDENCY_LOCK.md) · [Orin ARM64](deploy/orin_arm64/README.md) · [Foxglove](deploy/foxglove) |
