# G1 V2 任务监护与只读体检

`g1_nav_supervisor` 独立运行，现有 `navigation_3d.launch.py` 不会自动启动它。监护范围是 Nav2 的 `/navigate_to_pose`。节点不发送导航目标或速度，不调用 Unitree SDK。它会主动撤单，必要时在 `/g1/e_stop` 发布 `true`。原执行器、避障和现场急停措施仍需保留。

## 只读体检

在工作区根目录加载 ROS 2 Humble 和 `install/setup.bash` 后运行。离线检查也可以直接用 Python 和 PyYAML 运行，示例中的路径按实际地图和航点文件替换。

```bash
PYTHONPATH=src/g1_nav_supervisor python3 -m g1_nav_supervisor.g1_preflight_check \
  --offline --map-yaml maps/lab_floor1/map.yaml --waypoints waypoints/default.yaml \
  --json-out /tmp/g1-lab-preflight.json

ros2 run g1_nav_supervisor g1_preflight_check --online --duration-sec 4
# 如启用 T2，传入已合并 stvl_fused_overlay.yaml 的完整生效配置
ros2 run g1_nav_supervisor g1_preflight_check --online --params /tmp/nav2_effective.yaml
```

- 默认离线。可同时传入 `--offline --online` 合并检查。默认地图是 `maps/default/map.yaml`，`--pcd` 默认取地图同目录的 `map_3d.pcd`，离线 `--params` 默认取 `src/g1_nav_bringup/config/nav2_mppi_stvl_params.yaml`。
- 离线读取 trinary 地图和 8 位 P2/P5 PGM，按原点平移、旋转、分辨率、图像行方向和占用阈值逐点验证 `waypoints` 字典。非 map 坐标、非有限值、越界、障碍和未知栅格均阻断。检查的是航点中心，无法据此判断整机净空或路径可达性。地图和配置中的重复 YAML 键会阻断。
- PCD 支持项目生成的 ASCII 与小端 binary，要求标量字段包含 x、y、z，SIZE、TYPE、WIDTH、HEIGHT、POINTS 与全部记录一致。逐点检查有限值和 XYZ 各轴绝对值不超过 1000 m。按定位器默认 0.15 m 体素降采样后至少保留 10 点，符合 ICP 的最低输入要求。此项不评估几何可定位性。
- 配置检查覆盖 V2 矩形停障与减速区、扫描输入、速度链路和上限、STVL、MPPI 足迹与未知区规划策略。逐一检查 STVL 生效源，仅允许 `mid360_3d_obstacles` 对应 `/g1/obstacle_cloud` 或 `fused_obstacles` 对应 `/g1/fused_obstacle_cloud`，均须启用 PointCloud2 标记。支持同时配置两者。
- 在线传入 `--params` 时检查相应话题，若发现 `local_costmap` 的实际订阅与该配置不一致则阻断。仅运行 `--online` 且未传参数文件时，按 ROS 图上 `local_costmap` 对上述话题的订阅选择，尚未发现订阅时按 Mid-360 基线检查。
- 在线只订阅与查询 ROS 图。检查 `/scan`、`/odom` 和定位状态至少 4 Hz 且延迟不超过 0.35 s，障碍云至少 3 Hz 且不超过 0.5 s，执行器有效 FSM 采样至少 1 Hz 且间隔与延迟均不超过 0.5 s。还需 TF 直接父子关系及整链连通、Nav2 状态发布端与撤单服务、TRACKING 且 TF 有效、行走 FSM 和无急停。检测到监护节点时，另查其健康消息和 READY 状态。体检不会向服务发请求或发布速度、目标、急停。
- 退出码 0 表示通过，1 表示有阻断项，2 表示参数或报告写入错误。交互终端默认彩色，设置 `NO_COLOR` 可关闭。JSON 含 `ok` 和 `checks`，各条含 `name`、`ok`、`detail`。`--json-out` 只新建文件，每次请使用新路径。

## 监护和恢复

在受控的模拟 ROS 图中，先启动监护，再提交任务。可用下列命令观察及操作，两个 Trigger 都会改变监护状态。

```bash
ros2 run g1_nav_supervisor g1_mission_supervisor
# 在另一个终端观察状态
ros2 topic echo /g1/system_health
# 需要紧急暂停任务时，请求撤单并锁存软急停
ros2 service call /g1/supervisor/cancel_all std_srvs/srv/Trigger '{}'
```

| 状态 | 进入条件及处理 |
| --- | --- |
| BOOTING | 空闲冷启动等待完整有效输入。执行器 dry-run 无 SDK 读数，`fsm_id=null` 不能证明处于行走状态，在线体检也会阻断。已有活跃目标时输入不完整会撤单。 |
| READY | 心跳正常、定位 TRACKING、TF 有效、执行器无故障、FSM 为 500 或 801，且无在途目标。仅此状态允许提交新任务。 |
| NAVIGATING | 存在未结束目标。Nav2 的 CANCELING 仍算活跃。 |
| DEGRADED_HOLD | 连续 DEGRADED 未达上限或心跳处在宽限期。暂停放行新任务，保留当前目标，恢复后回到 READY 或 NAVIGATING。 |
| FAULT_CANCELLED | LOST、退出行走 FSM、执行器错误、定位无效、持续降级或心跳过期时立即请求撤单并锁存。该状态表示已作出撤单决定，仍需观察服务响应和目标终态。 |
| ESTOP_LATCHED | 急停话题或执行器报告急停、人工 cancel_all、撤单超时升级均进入此态。优先级最高。 |

节点启动参数 `heartbeat_timeout_sec=0.30` 适用于定位、扫描和里程计，`motion_timeout_sec=1.15` 适用于执行器状态消息。两者另加 `heartbeat_grace_sec=0.05`，超过 0.35 s 和 1.20 s 分别撤单。连续定位降级达到 `max_degraded_sec=1.0` 即撤单。扫描需覆盖整周且含有效回波。时间戳必须递增，源时间与单调接收时间均受检查。另有更严格的 FSM 采样检查。

执行器保留 `dry_run=true`、`enable_motion=false` 默认值。dry-run 不初始化 SDK。非 dry-run 时用独立只读客户端和单个后台线程轮询 GetFsmId，默认每 0.20 s 发起一次。空闲、运动禁用及急停期间均采样。每次读取从请求开始计时，出错、超过 0.35 s 或采样时钟不前进即失效。阻塞期间不会累积请求或阻塞 ROS 回调，停止指令使用独立客户端。

`/g1/motion_status` 保留原字段，新增 `fsm_stamp_ns`（查询开始时的 ROS 时间）与 `fsm_valid`。有效新样本、急停和错误变化会触发报告，无样本时也定期报告无效状态。监护与在线体检拒绝缺少采样信息的旧执行器、无效读数、重复或未来时间戳和超过 0.50 s 的样本。升级时请同时更新控制与监护包，并使用同一 ROS 时钟。

`/g1/system_health` 为 5 Hz 的 String JSON，切换状态时额外发布。查看 `age_ns`、`fault_reasons`、`localization.reject_reason`、`motion` 和 `counters`。未收到的心跳显示为 null。动作状态和急停是事件流，不按周期判超时。`allow_new_goals` 供上层客户端遵守，独立节点无法拦截其他客户端的提交。在故障锁存期间发现新目标 UUID 会再次撤单。

撤单使用 `/navigate_to_pose/_action/cancel_goal` 的全零 UUID 和时间戳。单次只等待一个请求，250 ms 无响应则丢弃本地等待，失败后间隔 150 ms 重试。服务暂不可用时持续探测。自发起撤单起满 450 ms 仍在等待响应或目标结束，会升级软急停。Trigger 接受请求不代表目标已停止。确认 `cancel_pending=false`、`goal_active=false`，并核对 `cancel_error` 和现场状态。

1. 排除原故障，确认机器人已停、没有活跃目标，定位与心跳均恢复。
2. 若发生软急停，现场确认安全后显式执行 `./scripts/e_stop.sh clear`，等 `/g1/motion_status` 报告 `e_stop=false`、`fsm_valid=true` 且 `fsm_id` 为 500 或 801。执行器丢弃解除前的缓存和在途查询，监护要求采样时间严格晚于收到解除信号的时间。监护从不发布解除急停指令。
3. 人工调用 `ros2 service call /g1/supervisor/reset std_srvs/srv/Trigger '{}'`。仍有故障、处于宽限期、撤单未确认或目标未结束时，服务会拒绝并给出原因。复位成功后确认 READY，按需重新提交目标。

锁存保存在节点进程内。重启后需重新核对执行器急停状态与任务状态。上述时限是软件判定参数，不能据此推断实际制动时间。

## 隔离验证

在工作区根目录执行。测试使用模拟传感器、模拟 TF 和真正的 ROS 2 CancelGoal 服务，所有测试接口重映射或使用独立命名空间。

```bash
docker run --rm --network none -e ROS_DOMAIN_ID=83 -e ROS_LOCALHOST_ONLY=1 \
  -u "$(id -u):$(id -g)" -v "$(pwd):/workspace" -w /workspace \
  --entrypoint bash nvgear/gr00t_wbc:latest -lc '
    set -e
    source /opt/ros/humble/setup.bash
    export HOME=/tmp/ros_home
    mkdir -p "$HOME"
    colcon build --symlink-install
    source install/setup.bash
    colcon test --event-handlers console_direct+
    colcon test-result --verbose
  '
```
