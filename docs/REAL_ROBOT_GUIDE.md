# Unitree G1 实机建图与定点导航操作指南（V2 主力 3D 栈 + V1 轻量 2D 栈）

本工程同时提供两套完整的实机运行栈：
- **V2 主力版（推荐）**：`FAST-LIO2` 6-DoF 紧耦合建图 + `g1_3d_localizer` 3D ICP 重定位 + `STVL` 3D 时空体素避障 + `MPPI` 全向步态 Nav2；
- **V1 轻量回退版**：`/dog_odom` + `SLAM Toolbox` + `AMCL` + `Regulated Pure Pursuit`。

---

## 0. 构建容器与编译工作区

```bash
cp .env.example .env   # 按需修改 LOCAL_UID / LOCAL_GID / G1_NETWORK_INTERFACE
docker compose build g1-nav
docker compose run --rm g1-nav bash
colcon build --symlink-install && source install/setup.bash
```

---

## 1. 接机只读开机自检

宿主机配置有线接口（以 `enp6s0` 为例）：

```bash
sudo ip link set enp6s0 up
sudo ip address replace 192.168.123.222/24 dev enp6s0
```

容器内执行一键只读自检：

```bash
./scripts/check_g1.sh
```

自检会依次确认：有线连通、`ping 192.168.123.164`、`/dog_odom` 与 `/utlidar/cloud_livox_mid360` 话题、Mid-360 倒装/正装推荐配置（`g1_29dof_rev_1_0_inverted` 或 `g1_29dof_rev_1_0_upright`）以及 G1 当前 FSM 状态（行走需 `500` 或 `801`）。

---

## 2. V2 主力流程：FAST-LIO2 3D 建图 → STVL + MPPI 全向定点导航

### 2.1 3D 在线建图（推荐遥控器带走）

```bash
./scripts/start_mapping_3d.sh lab_floor1 --profile g1_29dof_rev_1_0_inverted
```

建图完成后，在第二个容器终端一键保存 3D 点云地图并自动投影生成干净的 Nav2 2D 地图：

```bash
./scripts/save_map_3d.sh lab_floor1
```

输出位于 `maps/lab_floor1/`：`map_3d.pcd`（给 3D ICP 定位）+ `map.yaml` / `map.pgm`（给 Nav2 全局规划）。

### 2.2 3D 定位与 MPPI + STVL 自主导航

先做 **Dry-Run** 规划与定位检查（默认禁止向真机发送速度）：

```bash
./scripts/start_navigation_3d.sh lab_floor1
```

在 RViz2 中用 **2D Pose Estimate**（或命令行 `g1_waypoint_nav set-initial <name>`）给出大致初始位姿，`g1_3d_localizer` 会自动执行多航向 3D ICP 精配准。确认 `/g1/localization_status` 收敛、3D 障碍点云与路径正常后，加 `--live` 启动实机运动：

```bash
./scripts/start_navigation_3d.sh lab_floor1 --live --max-vx 0.35 --max-vy 0.14 --max-wz 0.55
```

> 若想在 V2 中使用腿式 `/dog_odom` 代替 FAST-LIO2，可附加 `--odom dog_odom`。

---

## 3. V1 轻量流程：2D SLAM Toolbox + AMCL / SLAM 定位

```bash
# 2D 在线建图 & 双格式存图（.yaml/.pgm + .posegraph/.data）
./scripts/start_mapping.sh --profile g1_29dof_rev_1_0_inverted
./scripts/save_map.sh lab_floor1

# 2D 导航（先 dry-run，确认后加 --live；可切 --mode slam_toolbox）
./scripts/start_navigation.sh lab_floor1
./scripts/start_navigation.sh lab_floor1 --live
```

---

## 4. 采点、单点导航与多点巡航（`g1_waypoint_nav`）

```bash
# 实时保存当前 map -> base_footprint 位姿为命名航点
ros2 run g1_nav_control g1_waypoint_nav save dock
ros2 run g1_nav_control g1_waypoint_nav save desk_a
ros2 run g1_nav_control g1_waypoint_nav save lab_bench

# 查看航点 / 发布初始位姿
ros2 run g1_nav_control g1_waypoint_nav list
ros2 run g1_nav_control g1_waypoint_nav set-initial dock

# 单点导航 / 多点巡航（Ctrl+C 立即取消当前 Nav2 目标）
ros2 run g1_nav_control g1_waypoint_nav goto desk_a
ros2 run g1_nav_control g1_waypoint_nav patrol desk_a lab_bench dock --wait-sec 2.0
```

---

## 5. 多级安全门与一键软急停

- 默认 `dry_run=true, enable_motion=false`，必须显式传 `--live` 才向 Unitree SDK 发速；
- Nav2 `Collision Monitor` 监控前方 0.45 m 停障区与 0.85 m 减速区；
- `g1_cmd_vel_executor` 内置死区过滤、非对称加减速平滑、[独立只读 FSM 采样与时效校验](MISSION_SUPERVISOR.md)（500/801）、看门狗超时停机与退出自动停机；
- 任意时刻在任意终端执行软急停：

```bash
./scripts/e_stop.sh        # 立即锁死急停并停机
./scripts/e_stop.sh clear  # 现场确认安全后解除
ros2 topic echo /g1/motion_status
```

---

## 6. 实机速度跟踪与刹停距离标定（校准 MPPI 与停障区）

首次上真机后，建议在空旷场地被动记录一段 20–30 秒低速起停与侧移数据，用 `g1_vel_calibrator` 校准 `nav2_mppi_stvl_params.yaml`：

```bash
# 终端 1（完全只读，不发任何运动指令）：记录 /cmd_vel 与 /odom
ros2 run g1_nav_control g1_vel_calibrator record --output runtime/vel_calib.csv --duration 30

# 完成后离线分析，直接输出跟踪增益、步态滞后 tau、实测刹停距离与建议 MPPI/PolygonStop 参数
ros2 run g1_nav_control g1_vel_calibrator analyze --input runtime/vel_calib.csv
```


## V2 定位和速度联锁

建图与导航共用 `fast_lio_mid360.yaml` 的固定外参。锁定的 [FAST-LIO 源码](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/src/laserMapping.cpp) 中，`camera_init → body` 给出 IMU 位姿。桥接先算
`T_world_center = T_world_imu · T_imu_lidar · inverse(T_center_lidar)`，再锚定原点、拆分平面位姿和残差。桥接拒绝在线估计模式。切换外参后，复核旧地图的定位偏差和当前安装方向。

障碍点云以原始时间戳查询 `base_footprint ← livox_frame`，ICP 以同一时刻查询 `odom ← base_footprint`。所有节点需共用时钟。只读检查可用 `ros2 topic echo /g1/localization_status`，关注 state、reject_reason 和 stamp_ns。

- UNINITIALIZED、LOCALIZING 和 LOST 都暂停发布 map → odom，V2 执行器拒绝速度。TRACKING 正常跟踪。一次 ICP 拒收可进入 DEGRADED，最长保留至上次成功帧后 1.5 s。
- 点云超过 0.50 s、里程计超过 0.35 s、缺少对应 TF 或里程计跳变会禁止运动。恢复需新帧通过 ICP。持续失配时使用 /initialpose 重新指定位置并搜索航向。慢速全局搜索的过期解仅作下一帧初值。
- 执行器独立检查定位心跳和 /scan，任一超过 0.35 s 即清空目标并请求停车。空扫描、无有效回波或覆盖不足也会禁止运动。恢复后需新的速度消息。此联锁由 navigation_3d.launch.py 开启，不会取消 Nav2 已接收的目标。
- V2 停止区为前后各 0.50 m、左右各 0.46 m，减速区为前后各 0.85 m、左右各 0.65 m。共用的激光投影与滤波下限调至 0.20 m，V1 同样受此变更影响。自身过滤框仍屏蔽前后各 0.30 m、左右各 0.36 m 内的矩形区域。孤立点、遮挡和传感器盲区仍会漏检。上述阈值是初值，需在受控环境核验近距回波及各方向制动余量。
