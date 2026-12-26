# FAST-LIO2 回环与位姿图后端

`g1_nav_slam_backend` 面向单层室内建图。它从局部 XYZ 点云检索重访位置，以点到平面 ICP 验证回环，优化关键帧的 x、y 和 yaw，再拼接三维 PCD。高度沿用里程计观测，roll 和 pitch 在入库前作用于局部点云。节点不发布 TF 或运动命令，不改变现有 launch 文件。

## FAST-LIO2 建图与 Nav2 自主导航

[查看四点自主导航视频、验收指标与复跑脚本](../src/g1_nav_slam_backend/demo/lab/full/README.md)。完整实验室仿真使用带帧内时间的 Livox CustomMsg 和 IMU 运行上游 FAST-LIO2。基于导出的点云和栅格重新启动定位，四个 Nav2 目标全部成功。下方早期后端试验使用注入漂移的里程计，两个试验的误差指标分别统计。

## G1 实验室仿真演示

[查看视频、指标与复跑脚本](../src/g1_nav_slam_backend/demo/lab/README.md)。左上角显示按时间累积的点云与优化轨迹。在一圈实验室仿真中，后端从 51 个关键帧中验证了 7 条回环约束，将注入漂移后的平面轨迹均方根误差从 24.81 cm 降至 1.72 cm。行走使用宇树 SDK2 的进程内仿真接口。

## 仿真和录包回放

以下命令在同一个 ROS 2 Humble 测试容器内使用。构建工作区后，在每个终端加载环境，测试时保持容器网络隔离。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=81 ROS_LOCALHOST_ONLY=1
export RUN_DIR=/workspace/maps/pgo/run01
```

用新的输出目录启动记录，再播放包含两路输入的仿真数据。已有关键帧的目录会被拒绝，避免把两次建图拼在一起。

```bash
ros2 run g1_nav_slam_backend g1_pgo_node --ros-args -p output_dir:="$RUN_DIR"
```

| 参数 | 默认值 | 约定 |
| --- | --- | --- |
| `odom_topic` | `/Odometry` | `nav_msgs/Odometry`，父帧 `odom_frame=camera_init`，子帧 `local_frame=body` |
| `cloud_topic` | `/cloud_registered_body` | `sensor_msgs/PointCloud2`，帧名须与里程计子帧相同，XYZ 为 FLOAT32 |
| `world_to_level_rpy` | `[0.0, 0.0, 0.0]` | 从里程计世界系转到 Z 朝上水平系的固定旋转，按 X、Y、Z 顺序，单位 rad |
| `map_frame` | `map` | 优化后 Path 的坐标系名，首帧固定在调平后的初始位姿 |
| `sync_slop_sec` | 0.05 | 近似时间同步窗口，关键帧采用点云时间戳 |
| `keyframe_translation_m` / `keyframe_rotation_rad` | 0.75 / 0.261799 | 相对上个关键帧，平移或偏航有一项达到阈值即保留 |
| `scan_voxel_size` / `voxel_size` | 0.08 / 0.05 | 局部点云和全局地图的体素边长，单位 m |

输入必须是里程计子帧下的**局部点云**。全局 `/cloud_registered` 已包含位姿，再变换会破坏地图。默认假定 `camera_init` 的 Z 轴向上。倒装传感器需要先核对初始化世界系与重力的关系。仅当世界系本身需要翻转或倾斜补偿时配置 `world_to_level_rpy`，不应重复应用已包含在里程计姿态中的外参。

也可同时使用现有桥接节点与地面过滤器的输出。该组合只保留经过过滤的障碍物，地面点会减少。

```bash
ros2 run g1_nav_slam_backend g1_pgo_node --ros-args \
  -p output_dir:="$RUN_DIR" -p odom_topic:=/odom -p cloud_topic:=/g1/obstacle_cloud \
  -p odom_frame:=odom -p local_frame:=base_footprint
```

## 在线结果和保存

每次接受关键帧都会更新 `/g1/pgo_path`（`nav_msgs/Path`）。验证到新回环时立即重算全图，两次求解之间按里程计增量延伸已校正轨迹。每 0.5 秒发布一次 `/g1/pgo_status`（`std_msgs/String` 中的 JSON）。`invalid_pairs` 统计配对后因帧名、时间、姿态或点云异常丢弃的输入。`dropped_pairs` 统计后台队列已满或记录已停止时丢弃的配对。未在同步窗口内配对的消息不计入两者。

```bash
ros2 topic echo /g1/pgo_status --once
ros2 service call /g1/pgo/optimize_and_save std_srvs/srv/Trigger '{}'
```

服务处理排在请求之前的已入队数据，固定关键帧范围和优化结果，再与后续采集并行生成文件。最后一次保存前应让回放结束，确认状态中的 `keyframes` 已稳定。空图、求解失败或写入错误会返回 `success=false`。记录时每帧独立写到 `keyframes/00000000/{pose.json,cloud.pcd}` 这样的目录，离线回放按顺序检查时间、点数和 XYZ 校验和。记录中断后仍可重跑已提交的完整帧。

| 输出 | 内容 |
| --- | --- |
| `map_3d_pgo.pcd` | 重建后的二进制 XYZ 地图，跨帧体素按点数加权求质心 |
| `trajectory_pgo.csv` | `x,y,z,yaw,stamp_sec`，每个关键帧一个视点，位置单位 m，偏航单位 rad |
| `pgo_report.json` | 关键帧数、地图点数、回环统计、迭代数、收敛状态、约束残差与参数 |

## 离线重跑和 Nav2 转图

离线命令从原始里程计位姿和调平后的局部点云重新检索回环，JSON 同时写入标准输出和结果目录。重跑时若在线用了自定义后端参数，按报告中的 `config` 传入等值选项。参数名把下划线换为连字符，例如 `min_keyframe_gap` 对应 `--min-keyframe-gap`。所有选项见 `g1_offline_pgo --help`。

```bash
export OUT="$RUN_DIR/replay"
ros2 run g1_nav_slam_backend g1_offline_pgo \
  --keyframes "$RUN_DIR/keyframes" --output-dir "$OUT" --kernel huber
ros2 run g1_nav_localization g1_pcd_to_nav2_map \
  --pcd "$OUT/map_3d_pgo.pcd" --trajectory "$OUT/trajectory_pgo.csv" \
  --output-dir "$OUT/nav2"
```

## 判定回环与解读报告

1. Scan Context 在 20 环、60 扇区中记录相对最低高度的最大值。默认半径 40 m，高度范围为 −2 至 4 m。排除序号差小于 15 的帧后，以 Ring Key 的 L2 距离粗筛，再用列余弦循环相关估算从当前帧到历史帧的 yaw。默认最多检查 3 个候选，最低分 0.50。
2. 复用定位包的点到平面 ICP，以重合位置和里程计给出的偏移作为初值。默认内点率至少 0.60、RMSE 至多 0.12 m、平移海森矩阵最小特征值至少 5、条件数至多 35。退化走廊和缺少法向约束的结果会被拒绝。每帧最多保留一条验证通过的边。
3. 图优化固定第 0 帧，使用稀疏 LM 和 IRLS，Huber 或 Cauchy 核只作用于回环。优化前允许回环与里程计相差至多 3 m 和 35°。求解后仍超过 0.35 m 或 10° 的回环会被移除，随后从原始轨迹重新求解。
4. 默认每条里程计边的平移和偏航标准差为 0.04 m、0.0002 rad，回环边为 0.04 m、0.005 rad。这组默认值用于偏航较稳定的合成场景。应根据录包噪声和关键帧间距评估 `odom_xy_sigma_m`、`odom_yaw_sigma_rad`、`loop_xy_sigma_m` 和 `loop_yaw_sigma_rad`，尤其是存在显著航向漂移时。

`verified_loops` 统计通过 ICP 与里程计一致性检查的边，`accepted_loops` 统计求解后保留的边。`rejected_loops` 按实际检查的候选累计，含低分、配准失败、退化及优化后剔除，分类见 `rejection_reasons`。`before` 和 `after` 衡量同一组保留回环的平移和偏航残差 RMSE。无回环时两项为 `null`，仍可导出里程计地图。绝对轨迹误差 ATE 需要独立真值，合成测试以首帧为锚点在全部位姿上计算水平 ATE RMSE，不做事后刚体对齐。
