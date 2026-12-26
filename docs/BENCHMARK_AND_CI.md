# G1 导航回归基准与 CI

从仓库根目录运行。默认种子为 42，可用 `--seed 7` 等参数换一组测量噪声。每个场景独立初始化随机数生成器，回放顺序不改变数据。两种模式都会生成每场景一份二进制 XYZ PCD、配对轨迹 CSV 和全套 `benchmark_report.json`、`benchmark_report.md`。任一场景缺少必要数据、出现异常或越过门限，程序返回非零退出码。

## 快速离线回归

需要 Python 3.10+、NumPy、SciPy 和 PyYAML。安装 pytest 可运行自测。

```bash
python3 -m pytest -v tools/benchmark/test_benchmark.py
python3 tools/benchmark/run_benchmark.py --mode offline --out-dir log/benchmark/offline
```

离线回放直接调用三个包的里程计校验和启动资格、扫描滤波、FAST-LIO 位姿变换、地面滤波、ICP、定位健康状态、速度斜坡及看门狗。测试驱动按模拟时钟调度联锁和急停。离线急停在同一时间步完成，0 ms 仅表示同步逻辑行为。测 DDS 延迟或验证节点回调需运行下一节。

## 隔离的 ROS 2 Humble 回放

仅限测试容器，使用独立网络命名空间、回环通信和 DDS 域 84。执行器始终使用 `dry_run=true`、`enable_motion=false`、`require_localization=true`，侧向速度上限为 0.20 m/s。无需机器人、Unitree SDK、GPU 或外部 ROS 节点。

```bash
docker run --rm --network none -u "$(id -u):$(id -g)" \
  -v "$PWD:/workspace" -w /workspace --entrypoint bash \
  -e ROS_DOMAIN_ID=84 -e ROS_LOCALHOST_ONLY=1 -e HOME=/tmp/ros_home \
  -e OPENBLAS_NUM_THREADS=1 -e PYTHONDONTWRITEBYTECODE=1 \
  nvgear/gr00t_wbc:latest -lc '
    set -e
    mkdir -p "$HOME"
    source /opt/ros/humble/setup.bash
    colcon build --symlink-install
    source install/setup.bash
    colcon test --return-code-on-test-failure --event-handlers console_direct+
    colcon test-result --verbose
    python3 -m pytest -v tools/benchmark/test_benchmark.py
    python3 tools/benchmark/run_benchmark.py --mode offline --out-dir log/benchmark/offline
    python3 tools/benchmark/run_benchmark.py --mode ros2_live --out-dir log/benchmark/live
  '
```

每个场景单独启动一个节点进程，六个实际节点共用一个单线程执行器。驱动进程通过 DDS 按 10 Hz 注入合成数据，并采集已发布的结果。

| 输入 | 节点与观测点 |
| --- | --- |
| `/dog_odom` | `g1_odom_tf_node` 的里程计和 TF 输出重映射到 `/benchmark/dog_odom` 和 `/benchmark/dog_tf`，避免重复发布同一 TF |
| `/Odometry` | `g1_fastlio_odom_bridge` 根据项目配置的固定 IMU 外参发布 `/odom` 和动态 TF |
| `/utlidar/cloud_livox_mid360` | `g1_pointcloud_ground_filter` 用静态雷达外参及动态 TF 将雷达系点云转换到 `base_footprint`，发布 `/g1/obstacle_cloud` |
| `/initialpose` 和障碍点云 | `g1_3d_localizer` 使用 20 Hz 检查定时器消费新扫描，通过 `/g1/localization_status` 提供配准位姿和退化标记 |
| `/scan_raw` | `g1_scan_filter` 发布 `/scan`，检查自体回波是否剔除，并将扫描送到执行器 |
| `/cmd_vel`、`/g1/e_stop` | `g1_cmd_vel_executor` 执行真实回调。观测器透传原 dry-run 接口并记录每次速度输出和停机原因 |

`/benchmark/events` 只传观测数据。定位观测器将成功配准的源扫描时间戳与状态消息配对，重复心跳不计入样本。急停延迟从驱动调用 DDS 发布前计至执行器 dry-run 的 `stop()` 返回，使用同一主机的单调时钟，避开 2 Hz 运动状态抽样误差。回放从 FAST-LIO 输出、原始投影扫描和控制命令处注入，不执行 FAST-LIO 前端、Nav2 规划或物理运动。速度误差表示执行器输出相对指令的偏差，无法据此推断实机步态或制动时间。

## 场景与判定

| 场景 | 注入与预期 |
| --- | --- |
| `nominal_multiroom` | 5 m 曲线路径穿过两扇错开的门洞，提供退化检测负样本 |
| `degenerate_corridor` | 20 m 无端墙平行走廊。沿程累积 5 cm 里程计偏差，单独检查 ICP 沿走廊的最大修正量 |
| `backwards_reloc_150deg` | 航向偏差 155°、位置偏差 0.30 m。每次运行一次全向搜索，位置误差不超过 0.10 m 且航向误差不超过 5° 时记录首个收敛帧，首帧编号为 1 |
| `sensor_fault_burst` | 两路里程计首帧 x 为 4.01e24。独立中断 6 帧扫描和 9 帧点云，分别触发扫描超时和定位 LOST。持续发送非零指令，检查停机、解除后无旧指令重放、收到新指令后恢复 |
| `omni_vel_and_estop` | 静止台架输入三轴正反阶跃，随后断发 7 帧指令触发看门狗，再恢复运动并急停。验证停机原因、延迟、锁存与恢复 |

传感器通过逐束最近墙面求交合成，加入 20 ms 残余扫描畸变、测距和方位噪声、随机丢束、地面点与自体回波。评价使用已知地图坐标系中的 SE(2) 真值，航向差取最短弧。ATE 不做事后对齐。RPE 从每个可用起点按真值累计路程 1 m 或时间 2 s 选取终点，插值后比较起点局部系中的相对位姿。静止场景的 1 m 分段数为 0，不输出该项 RMSE。漏配准由覆盖率单独约束。退化检测的精确率与召回率合并正常巡航和走廊样本，结果列在走廊下。

控制指标取看门狗断流前的连续阶跃段，按实际输出时间和最近收到的指令配对。加速度按真实时间差分，Jerk 按相邻加速度的区间中点差分。任一轴超限即计一次，允许 5% 时间抖动。加减速限制与执行器默认值一致，Jerk 限制取 20 Hz 下从最大加速切换到最大制动的跨度。强制停机按独立时限判定。联锁期间每个非零输出和异常保持状态都触发失败。

门限见 [thresholds.yaml](../tools/benchmark/thresholds.yaml)，场景配置覆盖 `common` 同名项。用 `--thresholds <文件>` 载入自定义配置，边界值计通过。误放行必须为零，联锁拦截率必须为 100%，调整 YAML 也不能取消这两项要求。

## GitHub Actions

[ci.yml](../.github/workflows/ci.yml) 在 push、pull request 和手动触发时使用官方 `ros:humble-ros-base-jammy` 容器。依次检查 Shell 语法、构建工作区、验证 YAML、RViz 和 Launch 上下文、运行全部包测试与基准自测、执行离线门限。离线步骤执行后，即使门限失败也上传 `g1-offline-benchmark` 中的 JSON 和 Markdown。实时 DDS 模式留在隔离容器中按需验证。
