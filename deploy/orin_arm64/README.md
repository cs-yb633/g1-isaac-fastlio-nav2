# 在 G1 Orin NX 上运行 V2 导航与 Foxglove

本套件在 Jetson Orin NX 16 GB 上运行仓库的 `navigation_3d.launch.py`。导航容器执行 FAST-LIO2、3D ICP、STVL、MPPI、Collision Monitor 和 Executor。另一个容器运行桥接与预览限速。笔记本或平板只需 SSH 客户端和 Foxglove，无需加入 ROS 图。

**出厂配置只做规划和监控。** Compose 固定 `dry_run:=true`、`enable_motion:=false`、`use_collision_monitor:=true`、`use_rviz:=false`。Executor 不初始化运动 SDK。服务启动前检查解析后的参数，环境文件没有运动开关。默认 `lo`、`ROS_DOMAIN_ID=85` 适合隔离测试。不要在同一 DDS 域并行启动会执行 `/cmd_vel` 的其他控制器。

## 网络与信任边界

```text
G1 内部有线网（可选）                    Jetson Orin NX
Mid-360 DDS 发布端 ── 指定单播 peer ──► eth0 / en* ─┐
                                                   ├─ CycloneDDS，禁用多播
板内数据源 / 隔离回放 ─────────────────► lo（默认） ─┘          │
                         ┌────────────────────────────────────┴───────────┐
                         │ navigation 容器       原始 IMU / 点云留在板内图 │
                         │ 3D 定位 → Nav2 → 碰撞监视 → dry-run Executor  │
                         └────────────────────────┬───────────────────────┘
                                       精确话题白名单 ↕ 3 个可发布话题
                         ┌────────────────────────┴───────────────────────┐
                         │ foxglove 容器  bridge 127.0.0.1:8766（内部）    │
                         │   ↓ 预览采样、限速         ↑ 发布类型检查       │
                         │                 127.0.0.1:8765                │
                         └────────────────────────┬───────────────────────┘
                                         Wi-Fi 上的 SSH 隧道
                                                  ↕
                                操作端 Foxglove ws://127.0.0.1:8765
```

- 两容器共享主机网络和 IPC，显式指定 `rmw_cyclonedds_cpp` 和 [XML](cyclonedds_orin.xml)。`dds_env.sh` 验证网卡，XML 只选一张网卡，`AllowMulticast=false`、`DontRoute=true`，本机及可选直连 peer 单播发现。默认参与者索引 0–48。找不到网卡或 peer 经网关路由时停止启动。
- `lo` 用于同机数据源。Humble 的 `ROS_LOCALHOST_ONLY=1` 会重复选择 `lo`，脚本在这个模式清除该变量并保留显式 XML。若传感器在另一板卡，把 `G1_NETWORK_INTERFACE` 改为实际内部有线网卡，将 `G1_DDS_PEER` 设置为同网段发布端 IPv4，并核实双方域号、单播发现及防火墙。网卡模式互斥，外部 DDS 进程也要使用匹配设置。不要把 Wi-Fi 桥接到内部网，也不要向操作端转发 RTPS。参见 [CycloneDDS 0.10 配置](https://cyclonedds.io/docs/cyclonedds/0.10.2/config/cyclonedds_specifics.html)。
- 编译包含 iceoryx 支持。默认 `SharedMemory/Enable=false`，不依赖 RouDi。只有在板端部署匹配的 RouDi、分配内存池且所有参与进程验证兼容后才可选择开启。`ipc: host` 本身不提供点云零拷贝。
- 两个 WebSocket 口只监听回环，均无独立身份认证。限定能登录板端的账号，建议对专用转发密钥配置 `permitopen="127.0.0.1:8765"`，禁止交互 shell 和其他转发。**不要转发 8766**，它会绕开预览限速和二次校验。仅允许一名操作员连接 8765。关闭隧道后核对本地端口已释放。

## 首次安装

板端准备可用的 ARM64 Ubuntu、Docker Engine、Docker Compose v2 或更新版本、SSH、Python 3 和 iproute2。宿主机上的地图检查还需要 `python3-yaml`、`python3-numpy`，使用 PNG 时另需 `python3-pil`。使用有 Docker 权限的非 root 用户。Docker 组具有主机管理权限，只授予可信维护人员。镜像内使用 Jammy 和 ROS 2 Humble。构建会访问 Docker Hub、Ubuntu、ROS、GitHub 和 PyPI。先检查 NVMe 空间、散热、电源、内存和时钟。

在仓库根目录执行以下命令。初始化脚本创建 `maps/default/`、`waypoints/`、`recordings/` 及 `deploy/orin_arm64/.env`，填入当前 UID/GID，保留已有配置并构建镜像。它不启动容器，也不自动启用服务。

```bash
cd deploy/orin_arm64
./setup_orin.sh
./check_orin_env.sh
docker compose --env-file .env -f compose.orin.yaml config
```

[镜像](Dockerfile.arm64) 随 Compose 选择 `linux/arm64`，构建时复查 `dpkg` 架构。[依赖锁](../../docs/DEPENDENCY_LOCK.md) 中六个仓库与根 Dockerfile 使用相同 SHA。锁表里的镜像摘要标记为 amd64，ARM 使用 `ros:humble-ros-base-jammy` 的对应平台。Nav2、MPPI、STVL、Collision Monitor 和 Foxglove 由 Humble apt 安装，基础标签与 apt 更新可能改变二进制版本。部署时记录 `docker image inspect g1-nav:orin-humble --format '{{.Id}}'` 和包版本。

- CMake、Make 和 colcon 全程单路构建，FAST-LIO 使用 Release、`-O2`，避免 16 GB 设备同时编译多个 PCL 模板。不要并发构建另一份镜像。若出现 OOM，先检查 `free -h`、`tegrastats` 和内核日志，停止其他高内存作业后重试。
- 先编译锁定的 CycloneDDS 0.10.x，指定 `CYCLONEDDS_HOME`，再由 pip 源码构建 `cyclonedds==0.10.2`。镜像编译项目 `src/`，源码变化后重建。`deploy/` 只读挂载，配置变更后重新创建服务。
- 导航与桥接 CPU 权重分别为 1024 和 256，内存软预留为 6 GiB 和 512 MiB。它们在资源争用时提供调度提示，不保证实时性或硬上限。运行中用 `docker stats` 和 `tegrastats` 观察。
- `check_orin_env.sh` 是只读检查。先用 `nvpmodel -q` 和 CPU governor 确认板端功耗模式，按对应 JetPack 的配置选用满足散热条件的性能档。用 `chronyc tracking`、`chronyc sources -v` 或 `journalctl -u ptp4l -u phc2sys` 核对时钟源、偏差和锁定状态。PTP 硬件时钟需同步到系统时钟，避免两个服务同时校时。检查脚本不会改功耗档、时间或网卡。

## 地图与启动

1. 在仓库 `maps/<MAP_NAME>/` 放置同一坐标系的 `map.yaml`、其 `image` 指向的栅格图（通常为 `map.pgm`）和 `map_3d.pcd`。YAML 使用地图目录内的相对路径。使用真实目录，避免绝对符号链接。地图只读挂载。`waypoints/`、`recordings/` 可写并随容器重建保留，录制时明确将输出指向 `/workspace/recordings/`。
2. 编辑本目录 `.env`，对照 [.env.orin.example](.env.orin.example) 核对 `MAP_NAME`、`EXTRINSIC_PROFILE` 和数据源。默认外参为 `g1_29dof_rev_1_0_inverted`，须与传感器安装方向一致。板端测试优先保留 `lo`、域 85。
3. V2 直接订阅 `/utlidar/cloud_livox_mid360` 与 `/utlidar/imu_livox_mid360`，需由同域数据源或录包回放提供。镜像编入 Livox 驱动，导航启动文件不会自动启动第二个雷达驱动。回放数据必须与 ROS 时钟和 TF 时间匹配，历史时间戳会被当前 V2 新鲜度门拒绝。
4. 以下命令均在 `deploy/orin_arm64` 执行。可先运行 `python3 -B validate_map.py ../../maps/default`，按实际目录替换 `default`。此命令只读地图，无需 Docker、ROS 或板端环境。`check_orin_env.sh` 在安装准备阶段只提醒地图问题，加 `--service` 后会阻止启动，并核对 Compose 的 `map` 和 `pcd_map` 都来自选定目录。前台测试结束按 Ctrl+C，再执行 `down`。

[启动检查](validate_map.py) 会解析 YAML，核对分辨率、原点、阈值、模式和栅格内容。支持 8 位 PGM（P5、P2）及 PNG。PCD 使用项目定位器支持的 ASCII 或未压缩二进制格式，字段、宽高、点数和数据长度须一致。所有 XYZ 坐标都须有限，单轴绝对值不超过 1,000 m。按定位器默认 0.15 m 体素降采样后须至少保留 10 个点。检查不能证明点云与栅格配准正确，部署前仍需核对坐标系。

```bash
./check_orin_env.sh --service &&
  docker compose --env-file .env -f compose.orin.yaml up --no-build --pull never --abort-on-container-exit
docker compose --env-file .env -f compose.orin.yaml down --timeout 30
```

只调试桥接时可运行 `docker compose --env-file .env -f compose.orin.yaml run --rm foxglove`。在有相同依赖和环境的 ROS shell 也可执行 `../foxglove/launch_foxglove_bridge.sh`。不要与常驻桥接实例同时运行。容器内另开终端时需显式加载环境，例如在宿主执行下列命令。

```bash
docker compose --env-file .env -f compose.orin.yaml exec navigation bash -c \
  'source /workspace/install/setup.bash && source deploy/orin_arm64/dds_env.sh && ros2 topic list --no-daemon'
```

### 可选 systemd 托管

在同一用户下执行 `./setup_orin.sh --install-service`，它会复用构建缓存，并用实际用户名和绝对目录安装 [单元模板](g1-nav-orin.service)。使用无空格且稳定的部署路径。先结束前台运行，再按需要启用。前台与 systemd 共用同一个 Compose 项目。

```bash
sudo systemctl enable --now g1-nav-orin.service
systemctl status g1-nav-orin.service
journalctl -u g1-nav-orin.service -f
# 停止并取消开机启动，保留地图、航点和录制
sudo systemctl disable --now g1-nav-orin.service
```

服务不在启动时联网拉镜像或构建。任一容器退出会联动停栈，systemd 限制 300 秒内最多启动 3 次。停止时发 SIGINT，Compose 等待 30 秒，systemd 超时 75 秒。Docker `local` 日志按每容器 10 MiB × 3 轮转，单元输出由主机 journald 保留策略和速率限制管理。回滚时停服务，恢复配套代码、镜像与 `.env`，重新检查后启动。

## 操作端面板

在笔记本上把 `orin-host` 替换成板端 SSH 主机名，平板使用等效的本地端口转发。

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8765:127.0.0.1:8765 orin-host
```

在 Foxglove 选择 Foxglove WebSocket，连接 `ws://127.0.0.1:8765`，导入 [g1_v2_layout.json](../foxglove/g1_v2_layout.json)。建议用支持 [FoxQL 文本运算的版本](https://docs.foxglove.dev/changelog/foxglove/v3.8.0)。旧版指示灯不兼容时以 Raw Messages 的 `data` 为准。

- 3D 固定在 `map`，显示 TF、栅格、蓝色先验云、橙色障碍云、局部代价图、绿色路径、MPPI 轨迹及红色碰撞区。下方 Plot 对比 `/cmd_vel` 与 `/odom.twist.twist` 的 vx、vy、wz，横轴为接收时间。`/scan` 可手动打开。
- 用 [3D 发布工具](https://docs.foxglove.dev/docs/visualization/panels/3d) 选择 **2D Pose Estimate**，在地图拖出位置和朝向，发送 `/initialpose`。核对定位回报 `state`、`localized`、`tf_valid`、`reject_reason` 及实际 TF。切换到 **2D Pose**，在地图拖出目标，向 `/goal_pose` 发送 PoseStamped。默认只验证规划。
- 右上红色按钮向 `/g1/e_stop` 发布 Bool `true`。必须在 `/g1/motion_status` 确认 `e_stop=true` 和回报持续更新。右下解除按钮发布 `false`，先取消活动任务并确认环境安全。解除后新速度可能立即到达。无线断开、状态陈旧、节点重启均不能保证急停锁定，软急停不能替代硬件急停。
- [桥接参数](foxglove_bridge_params.yaml) 只开放 `clientPublish`，禁用服务、参数、资源、隐藏话题及系统信息。仅允许上述三种发布，速度仅供读取。[桥接器变更记录](https://github.com/foxglove/foxglove-sdk/blob/ros-v3.7.1/ros/src/foxglove_bridge/CHANGELOG.rst) 说明旧版会忽略 `client_topic_whitelist`，所以 [网关](../foxglove/wireless_gateway.py) 独立检查发布话题、类型、编码和通道 ID，拒绝违规发布并断开连接。

## 单操作端带宽预算

白名单控制可以订阅什么。网关在 WebSocket 出口对显示副本采样，保留消息头和坐标系。大帧按 6,000 字节分片平滑发送，所有下行应用数据合计按 **240,000 B/s（1.92 Mbps）** 节流。上行交互独立转发。目标为正常链路下单端监控低于 3 Mbps，余量留给 WebSocket、SSH、TCP/IP 和无线开销。链路重传和其他业务需在现场测量。

| 数据 | 预览策略 | 典型载荷预算 |
|---|---|---:|
| 障碍云 | 1,000 点 × 12 B，最多 4 Hz | 0.39 Mbps |
| 局部代价图 | 120 × 120，2 Hz | 0.24 Mbps |
| MPPI | 每秒保留末尾 80 个 Marker，含当前配置的 40 个最优轨迹点 | 0.17 Mbps |
| 全局路径 | 最多 128 位姿，保留终点，2 Hz | 0.15 Mbps |
| 过滤扫描 | 720 距离，4 Hz，强度数组可能增加流量 | 0.10–0.19 Mbps |
| TF、里程计、速度、状态、碰撞区 | 保留各 TF 发布源，速度和里程计各 10 Hz，定位 5 Hz | 约 0.25 Mbps |
| 静态地图与先验云 | 栅格按块取最大值至长边 ≤400，云 ≤10,000 点 | 首次约 280 kB，计入节流 |
| 原始点云、IMU、FAST-LIO 中间云 | 白名单排除 | 0 Mbps |

持续流量按上述假设约 1.3–1.4 Mbps。初次连接、重订阅和换图需要额外时间。预览采样会丢细节，导航仍使用原始分辨率。后端单帧上限 32 MiB，过大地图须先控制地图规模。验收时对比操作前后独占隧道的接口字节差，用 `8 × 字节差 / 秒数 / 10⁶` 计算 Mbps，并记录延迟、丢包和重连峰值。应用层测试不等同于实测空口带宽。

## 故障排查

| 现象 | 检查与处理 |
|---|---|
| 启动即退出 | 看 `journalctl` 和 `docker compose -f compose.orin.yaml logs --tail 100`。核实镜像平台、目录权限、两份地图及 YAML 图像路径，修复后执行 `sudo systemctl reset-failed g1-nav-orin.service`。 |
| 看不到传感器 | 用 `ip -br addr` 和 `ip route get <peer>` 核对专用网卡、直连路由和双方域号。检查上游单播发现、QoS 及时间戳，不要改成自动选网卡。 |
| 重复选中 lo 或没有参与者索引 | 通过 `dds_env.sh` 进入统一环境，停止重复进程，检查域内参与者数量和 XML 路径。 |
| 编译找不到 ddsc 或 SDK | 核对 `CYCLONEDDS_HOME/lib/libddsc.so` 和 overlay 加载顺序。确保使用 ARM64 构建上下文，检查 apt 镜像是否提供 Humble ARM64 包。 |
| 无法连接或立即断开 | 板端用 `ss -lnt` 查 8765、8766 均仅监听回环，确认只有一位操作员，核对 SSH 转发和客户端是否额外发布 `/clicked_point` 或 `/cmd_vel`。不要直连内部端口。 |
| 有地图但没有 TF / 目标不规划 | 检查当前地图、外参、IMU 与点云时序，查看 Raw Messages 的状态和拒绝原因。确认 ICP 已对齐且 Nav2 生命周期节点激活。 |
| 预览延迟或抖动 | 检查 `tegrastats`、Wi-Fi 信号、重传和地图大小，关闭不必要的显示层。不要通过降低导航输入采样率来优化面板。 |
| 急停无确认或状态长时间不变 | 按现场安全流程使用独立硬件急停，核实执行器状态和链路。在收到新鲜确认前保持停止。 |

## 回归与离线联调

在仓库根目录运行 `python3 -B -m pytest -v deploy/tests`。测试依赖 PyYAML、NumPy、Pillow 和 pytest，逐个验证脚本语法、锁定值、配置、发布策略和布局。地图用例包含项目导出的有效地图及损坏样本，并用模拟的宿主机命令验证 `--service` 的退出码。

下列联调使用已构建的 ARM64 镜像，仅在断网容器中运行，不启动导航或机器人 SDK。它验证合成的 14 路显示流、初始位姿、导航目标、两种软急停消息、原始 IMU 过滤和对速度发布的拒绝。

```bash
docker run --rm --network none -e ROS_DOMAIN_ID=85 \
  -v "$PWD/deploy:/workspace/deploy:ro" g1-nav:orin-humble bash -ec '
  source deploy/orin_arm64/dds_env.sh
  deploy/foxglove/launch_foxglove_bridge.sh &
  pid=$!
  trap "kill -TERM $pid 2>/dev/null || true" EXIT
  sleep 2
  python3 deploy/tests/smoke_foxglove.py'
```
