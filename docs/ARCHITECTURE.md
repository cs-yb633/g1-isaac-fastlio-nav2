# G1 Nav 系统架构与工程边界

本工程面向真实 **Unitree G1（29DoF Rev 1.0 + Livox Mid-360）**，提供 **V2 主力 3D 导航栈** 与 **V1 轻量 2D 回退栈** 两套可切换架构。

## 1. 分层数据流

```text
V2 主力 3D 栈（推荐）：
  /utlidar/cloud_livox_mid360 + /utlidar/imu_livox_mid360
    -> FAST-LIO2 (6-DoF LiDAR-Inertial Odometry & 3D PCD Mapping)
    -> g1_fastlio_odom_bridge -> TF (odom -> base_footprint -> robot_center) + /odom
    -> g1_pointcloud_ground_filter -> /g1/obstacle_cloud (3D 去地面/机身)
    -> g1_3d_localizer (Point-to-Plane 3D ICP + Zhang-Singh 退化投影 + 360° 重定位) -> TF (map -> odom)
    -> Nav2 (SmacPlanner2D [allow_unknown=false] + MPPI Omni [consider_footprint=true] + STVL 3D + Collision Monitor)
    -> g1_cmd_vel_executor (限速/死区/非对称加减速/FSM 500,801/软急停/退出停机)
    -> Unitree G1 LocoClient

V1 轻量 2D 回退栈：
  /dog_odom -> g1_odom_tf_node (startup qualification) -> TF + /odom
  /utlidar/cloud_livox_mid360 -> pointcloud_to_laserscan -> g1_scan_filter -> RELIABLE /scan
  SLAM Toolbox (建图 / 定位) 或 AMCL -> Nav2 (Navfn A* + Regulated Pure Pursuit) -> g1_cmd_vel_executor
```

## 2. 核心鲁棒性设计

### 2.1 FAST-LIO2 适用规模与回环边界
FAST-LIO2 属于紧耦合 **LiDAR-Inertial Odometry + Mapping**，不包含全局回环检测（Loop Closure）与位姿图优化（PGO）：
- **实验室 / 中小型室内单层场景（轨迹 < 80–100 m）**：FAST-LIO2 建图配合加固后的 3D ICP 定位精度可靠，完全满足长期定点导航。
- **百米级大场地 / 跨楼层长期闭环建图**：存在低频累计漂移风险，建议在建图后端接入带回环与 PGO 的扩展（如 `FAST-LIO-SAM` / `SC-FAST-LIO` + GTSAM）后再导出 `map_3d.pcd` 给下游定位与 Nav2 使用。

### 2.2 3D ICP 定位安全门（`g1_3d_localizer`）
- **严格收敛门限**：同时要求 `inlier_ratio >= 0.35` 且 `rmse <= 0.15 m`。
- **长走廊退化检测与投影更新**：实时计算平移 2×2 海森子块特征值与条件数；在平行墙/长走廊退化场景下将位移更新投影到有约束的法向，防止纵向乱漂，并在 `/g1/localization_status` 上报 `degenerate=true`。
- **360° 两阶段重定位**：收到 `/initialpose` 后自动在 360° 范围（每 30° 共 12 个航向假设）粗筛并对 Top-3 执行 Point-to-Plane 精配准。
- **TF 缺失拒收与跳变保护**：`odom -> base_footprint` TF 不可用时直接拒收本次更新（绝不使用单位阵替代）；连续跟踪时拒绝超限单步跳变（默认 `>0.50 m` 或 `>0.45 rad`）。

### 2.3 3D PCD → 2D 地图 Free-Space Raycasting（`g1_pcd_to_nav2_map`）
- 支持传入建图轨迹视点或自动提取安全地面视点，向障碍物执行 2D 可见性射线清空（不穿透墙体），清晰区分 **Free (254)**、**Occupied (0)** 与墙后 **Unknown (205)**。
- 配合 `SmacPlanner2D` 的 `allow_unknown: false`，避免全局路径穿越未观测盲区。

### 2.4 G1 几何模型与实机速度标定
- V2 代价地图与 MPPI `CostCritic` 启用显式多边形 `footprint: [[0.24, 0.30], [0.24, -0.30], [-0.24, -0.30], [-0.24, 0.30]]`（匹配 G1 宽肩窄身尺寸，`consider_footprint: true`）。
- 提供只读实机标定工具 `g1_vel_calibrator`（`record` + `analyze`），用于实测 G1 的速度跟踪增益、步态响应滞后 $\tau$ 与刹停距离，反向校准 `nav2_mppi_stvl_params.yaml` 中的 `ax_min`、`vy_max` 与 `PolygonStop` 前探距离。

## 3. TF 权威约定

- 任何时刻 `map -> odom` 只能由唯一一个定位或建图节点发布（V2 为 `g1_3d_localizer`；V1 为 `amcl` 或 `slam_toolbox`）。
- `odom -> base_footprint -> robot_center` 只能由唯一一个里程计桥接节点发布（V2 为 `g1_fastlio_odom_bridge`；V1 为 `g1_odom_tf_node`）。
