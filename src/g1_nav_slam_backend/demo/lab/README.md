# Unitree G1 在实验室里走一圈，边走边建图

[查看原速视频 · 46.2 秒 · 1600 × 900](media/g1_lab_t1.mp4) · [建图结果](results/summary.json) · [后端文档](../../../../docs/PGO_BACKEND.md)

![四倍速预览。G1 绕行实验室，左上角同步显示逐步累积的点云和回环轨迹](media/preview.gif)

上图为四倍速预览。左上角的青色点来自模拟激光，亮绿色是最新一帧，黄色是行走轨迹和朝向。每当 ROS 2 节点发布新的 `/g1/pgo_path`，画面用当时已收到的关键帧重绘小地图。片尾停留 2.2 秒，方便查看优化结果。

## 这次跑出了什么

在 Lab Digital Twin 的 `lab_full 1.2.0` 中，G1 沿 12.19 m 的参考路线顺时针绕行一圈。仿真持续 44.02 秒，机器人在 42.02 秒收到停止指令，随后站立 2 秒。终点距起步站稳时的骨盆位置 2.60 cm，只有双脚与地面接触。

| 观察项 | 本次实测 |
| --- | --- |
| [行走与接触](results/verify_walk.json) | 保留 3,342 个实验室几何体，8,804 步动力学积分，2,201 帧状态可由电机控制量精确重放 |
| [SDK2 指令](results/verify_sdk.json) | 50 Hz，2,100 个速度周期，指令最大偏差为零 |
| [点云与里程计](results/summary.json) | 440 对输入，5,231,863 个回波，丢弃和无效计数均为零 |
| [回环与位姿图](results/pgo_report.json) | 51 个关键帧，28.2 秒首次回环，接受 7 条约束，拒绝 34 条候选 |
| 关键帧平面 ATE RMSE | 优化前 24.81 cm，优化后 **1.72 cm** |
| [地图导出](results/nav2.json) | 110,098 个三维点，Nav2 栅格 302 × 292，分辨率 5 cm |

**如何理解误差**　轨迹跟踪器使用 MuJoCo 骨盆真值。建图单独回放这次行走产生的传感器数据。模拟激光按 10 Hz 采样，每帧发射 12,800 条射线，量程 0.45–8 m，距离噪声标准差 8 mm。输入里程计取传感器真值，在水平面注入每秒 (+8, −6) mm 的漂移和每帧标准差 0.6 mm 的随机游走，末帧累计偏差 44.2 cm。ATE 在相同的 51 个关键帧上对照仿真真值计算，共用首帧原点，无事后轨迹配准。这里测量 T1 后端校正漂移的能力，未运行 FAST-LIO2 前端、Nav2 自主导航或真机测试。

## 行走接口与迁移边界

[行走适配器](walking/sdk_adapter.py) 复用项目的 `LocoCommandSink`、`UnitreeLocoBackend` 和[宇树官方 SDK2 的 LocoClient](https://github.com/unitreerobotics/unitree_sdk2_python/blob/65691c8a8bc53b98d3976dba4dbf9d5d20b2e7f5/unitree_sdk2py/g1/loco/g1_loco_client.py)。每个速度周期调用 `GetFsmId` 和 `SetVelocity`，终点调用 `StopMove`，保留官方 API 注册、请求头以及 IDL 编解码。官方停止调用与项目补发的零速指令合计两次，详见[行走记录](results/walk.json)。

通信层绑定到进程内模拟服务，行走时模拟状态为 500。速度指令有效期 0.35 秒，三个分量上限为 0.35 m/s、0.14 m/s、0.55 rad/s。脚本检查限幅、超时、看门狗、非行走状态拒发、停止和网络系统调用。仿真服务将解码后的速度交给 GR00T 的 Balance 和 Walk 策略，按 200 Hz 控制 29 个关节。未连接机器人，未验证真机固件、DDS 时延、制动和实际步态。

## 在已有仿真环境中复跑

仓库包含脚本、汇总指标与渲染视频。运行还需要以下本地资源，场景源文件、网格、权重和原始传感器数据未随视频发布。

- Lab Digital Twin 工程，含 `labtwin.rays` 和 `releases/lab_full-1.2.0/mujoco/lab_full.xml`。
- [GR00T-WholeBodyControl](https://github.com/NVlabs/GR00T-WholeBodyControl/tree/b042411fae38ee4d1af9aac82a37a1f8d14d6dd0) 放在 `$WBC_ROOT/upstream`，含 G1 网格、Balance 和 Walk 的 ONNX 权重。行走使用 Python 3.11、MuJoCo 3.3.4、PyTorch 和 ONNX Runtime。场景使用 libccd，保留网格地板。早期试跑在默认 nativeccd 下出现过跌倒，接触算法会影响结果。
- [项目锁定的 SDK2 与 CycloneDDS](../../../../docs/DEPENDENCY_LOCK.md)。行走环境需要 CycloneDDS Python 0.10.2 和兼容的 libddsc。如安装在独立目录，可设置 `CYCLONEDDS_HOME` 和 `CYCLONE_PYTHON`。
- 激光与渲染环境使用 MuJoCo 3.6.0、NumPy 1.26.4、SciPy 1.15.3、PyYAML、OpenCV 4.11 和 Pillow 9.0.1。主机还需 EGL、strace、FFmpeg（libx264）、DejaVu、Noto Sans CJK Medium 和 Bold。
- 本地 Docker 镜像 `nvgear/gr00t_wbc:latest`，含 ROS 2 Humble 和项目依赖。可通过 `ROS_IMAGE` 指定兼容镜像。容器使用 `--network none`，回放脚本会检查仅有回环网卡。

从本仓库根目录执行，路径均用绝对路径。

```bash
export LAB_TWIN=/path/to/Lab_Digital_Twin
export UNITREE_SDK=/path/to/unitree_sdk2_python
export WBC_ROOT=/path/to/groot_wbc
export WBC_PY="$WBC_ROOT/.venv/bin/python"
export RENDER_PY=/path/to/render-env/bin/python
bash src/g1_nav_slam_backend/demo/lab/run_demo.sh
```

[复跑脚本](run_demo.sh) 新建输出目录并打印路径。它先检查行走、接触和指令，再构建测试 ROS 2 工作区，经 `/Odometry` 和 `/cloud_registered_body` 回放数据。后端须收敛，至少接受一条回环，所有输入有效且无丢弃，关键帧平面 ATE 低于 5 cm 且优于输入。脚本逐字节比对在线保存与离线重算的 PCD、轨迹和报告，最后导出栅格并完整解码检查视频。

- `g1_lab_t1.mp4` 为原速视频，`frames.jpg` 为抽帧总览。
- `pgo/` 包含关键帧、`history.json`、`map_3d_pgo.pcd`、`trajectory_pgo.csv` 与误差报告。
- `nav2/map.yaml` 与 `nav2/map.pgm` 需要放在同一目录。
- `walk/` 包含行走轨迹、指令和接触验证结果，`scans.npz` 为仿真传感器数据。
