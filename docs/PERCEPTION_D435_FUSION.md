# G1 近地感知与 D435 融合

`g1_nav_perception` 提供两个独立节点。现有导航启动文件、定位输入、全局代价地图和 Collision Monitor 保持原配置。下面的命令只用于隔离仿真与回放。

## 运行

在 ROS 2 Humble 工作区完成构建后，分别在两个终端加载环境。测试使用独立网络命名空间和 domain 82。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=82 ROS_LOCALHOST_ONLY=1
config="$(ros2 pkg prefix --share g1_nav_perception)/config"
```

第一个终端运行深度处理节点。默认读取校正后的深度图和对应内参。

```bash
ros2 run g1_nav_perception g1_d435_obstacle_node --ros-args \
  --params-file "$config/d435_extrinsics.yaml" -p use_sim_time:=true
```

使用点云输入时，在该命令末尾追加 `-p input_mode:=pointcloud`。可用 `image_topic`、`camera_info_topic` 和 `cloud_topic` 匹配仿真数据源。第二个终端启动融合节点。

```bash
ros2 run g1_nav_perception g1_sensor_fusion_node --ros-args -p use_sim_time:=true
```

仿真器或回放工具须提供 `/clock`，各节点和消息使用同一时钟。使用系统时钟的合成测试可同时省略两个 `use_sim_time` 参数。

## 数据与坐标系

| 话题 | 消息与约定 |
| --- | --- |
| `/camera/depth/image_rect_raw` | Image，16UC1 毫米或 32FC1 米，光学坐标系，默认每 4 像素采样 |
| `/camera/depth/camera_info` | CameraInfo，同帧名和分辨率，时间位于图像采样前 0–100 ms，优先使用 P，P 全零时使用 K |
| `/camera/depth/color/points` | 可选 PointCloud2 输入，带 XYZ 和实际坐标系 |
| `/g1/obstacle_cloud` | 现有 Mid-360 障碍点云 |
| `/g1/d435_obstacle_cloud` | D435 正障碍和已确认的虚拟障碍 |
| `/g1/d435_ground_cloud` | 当前帧平面内点，供融合节点识别 Mid-360 残留的坡面回波 |
| `/g1/negative_obstacle_warning` | Bool，每个有效深度帧发布一次，确认下陷或空洞时为 true |
| `/g1/fused_obstacle_cloud` | 供 STVL 使用的障碍点云 |
| `/g1/perception_status` | String，包含 `stamp_ns`、`mode`、`mid360_healthy`、`d435_healthy` 的 JSON |

所有 `/g1/` 点云使用 `base_footprint`。节点按采样时间查询完整相机 TF，默认拒绝零时间、未来、超过 0.5 秒或已处理的样本。TF 延迟时通过有界队列等待。时钟回拨会清除历史数据和动态 TF。

完整 TF 缺失且允许 `use_extrinsics_fallback` 时，节点使用同一采样时刻的 `base_footprint ← torso_link`，再组合 G1 29DoF Rev 1.0 的固定关节。平移为 `[0.0576235, 0.01753, 0.42987]` 米，RPY 为 `[0, 0.8307767239493009, 0]` 弧度。回退只接受配置的相机连杆或光学帧，光学轴按右、下、前转换，假定光心与连杆原点重合。已有动态 TF 发生时间外推时继续等待。现有 `robot_center` 与 `torso_link` 的关系未核验，仿真需要提供完整相机 TF 或躯干 TF。详见 [TF 树约束](TF_TREE.md)。

## 地面与风险判定

- 先去除脚和机身包络，再按 2.5 cm 体素采样，默认要求 7 cm 内至少有两个其他体素点。包络和坡度参数可在 `d435_extrinsics.yaml` 调整。
- 在前方 2 m、横向各 1 m 内按固定随机种子做 RANSAC，再用正交最小二乘精化。默认允许 15° 坡度，地面在足底原点的偏移上限为 5 cm，内点距离上限为 2 cm。位姿误差过大可能使拟合失败。失败时沿用上次有效平面，初始或长时断流后使用 z=0，回退平面不用于剔除雷达障碍。
- 沿向上单位法向计算有符号距离。6 cm 至 1.65 m 的点进入障碍云，更高的点归入天花板。脚前 x 为 0.30–1.80 m、横向各 0.50 m 的区域按 10 cm 分格。低于 −12 cm 的实测点需要相邻九格合计至少三个低点。空洞需要前后都有可信地面且连续缺失至少 2×2 格。风险默认连续两帧才告警，在风险格中心生成高于地面和 z=0 的虚拟点。
- 未观测到远端地面的开放边缘、视场外区域和整幅失深无法可靠判定。没有有效深度时停止刷新输出，正常的无障碍场景则发布空障碍云。告警必须结合传感器健康状态使用。

## 融合与降级

融合以 Mid-360 采样时刻为基准，选择时间差不超过 80 ms 的最近可用 D435 帧，按 4 cm 体素去重。时间对齐为近似同步，不补偿两次采样间的运动。只有与该 D435 帧同时间戳的地面内点才能剔除 3.5 cm 内的雷达回波。地面证据缺失时保留雷达点。两路超时默认各 0.5 秒，可分别设置 `mid360_timeout_sec` 和 `d435_timeout_sec`。状态在切换时立即发布，平稳时约 10 Hz。

| mode | 输出 |
| --- | --- |
| `fused` | 双传感器配对成功，保留雷达时间戳 |
| `mid360_only` | D435 超时或超过同步容差时仅使用雷达。时间差过大时两个健康标志可能同时为 true |
| `degraded_d435_only` | 雷达超时，仅输出新 D435 障碍，保留其原时间戳 |
| `fault` | 两路均超时，停止发布障碍云，继续发布状态 |

## STVL 接入

在仿真启动配置中，将 `g1_nav_perception/config/stvl_fused_overlay.yaml` 放在 `g1_nav_bringup/config/nav2_mppi_stvl_params.yaml` 之后传给承载局部代价地图的 controller server。可在 ROS 2 launch 中这样组合。

```python
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

def config_file(package, filename):
    return str(Path(get_package_share_directory(package)) / "config" / filename)

parameters = [
    config_file("g1_nav_bringup", "nav2_mppi_stvl_params.yaml"),
    config_file("g1_nav_perception", "stvl_fused_overlay.yaml"),
]
```

覆盖文件只切换局部 STVL 的观测源。高度范围保留下坡低障碍，融合云使用 marking，清理依赖原有体素时间衰减，避免用单一视锥清除来自不同视点的观测。启动两个感知节点不会自动改写既有 Nav2 配置。测试覆盖 ROS 2 参数叠加与合成传感器回调。实际视场、遮挡、外参及 STVL 运行效果需要单独验证。
