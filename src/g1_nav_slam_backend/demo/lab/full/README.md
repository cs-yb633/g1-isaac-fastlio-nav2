# G1 实验室建图与四点自主导航

[完整视频 · 62.68 秒](media/g1_lab_full.mp4) · [建图指标](results/summary.json) · [导航回执](results/result.json) · [独立验收](results/metrics.json)

![G1 先用 FAST-LIO2 建图，再在建好的地图上完成四个 Nav2 目标](media/preview.gif)

视频前 28.8 秒为 1.5 倍速建图，随后为 2 倍速自主导航。左上角先按回环优化进度重绘已有关键帧，进入导航后显示导出的地图、蓝色规划线、黄色定位轨迹和目标点。预览动图截取了六段画面。

这张静态地图也用于两个单目标任务。看 G1 如何在[行人横穿](pedestrians/README.md)时停下让行，或在[推车挡路](avoidance/README.md)时重新规划。

## 本次结果

在 Lab Digital Twin `lab_full 1.2.0` 完整家具场景中分别启动两次 G1 动力学仿真。第一次采集建图数据，第二次重新启动 FAST-LIO2，读取第一次导出的 PCD 和 Nav2 栅格，只指定四个目标位姿。两轮从同一地点和朝向开始。

| 检查项 | 2026-12-26 的实测值 |
| --- | --- |
| 建图输入 | 431 帧 Livox CustomMsg、2,563,219 个回波、8,620 条 IMU |
| FAST-LIO2 | 前 3 帧用于初始化，之后 428 对里程计和去畸变点云，平面 ATE RMSE 6.445 mm |
| [回环](results/pgo_report.json) | 51 个关键帧，接受 2 条回环，关键帧平面 ATE RMSE 从 6.447 mm 降到 5.109 mm |
| 地图 | 65,081 点，301 × 294 像素，5 cm/格，在线与离线的 PCD、CSV 和报告逐字节一致 |
| 导航 | 42 次收到规划路径，938 条最终速度，218 次 ICP 更新全部通过，654 帧名义机身定位平面 RMSE 4.155 mm |
| [步态复核](results/verify_step.json) | 14,540 个动力学步，3,635 帧重新积分位置和速度误差为零。无跌倒、无足底以外的场景接触 |

| 目标 (x m, y m, yaw rad) | NavigateToPose | 回执时定位距目标 | 回执时仿真骨盆距目标 |
| --- | --- | ---: | ---: |
| (2.45, −0.44, −0.45) | SUCCEEDED | 7.50 cm | 6.91 cm |
| (1.05, −2.38, −2.35) | SUCCEEDED | 6.43 cm | 6.23 cm |
| (−0.70, −1.20, 2.65) | SUCCEEDED | 7.07 cm | 6.27 cm |
| (0, 0, 0) | SUCCEEDED | 7.72 cm | 8.06 cm |

终点为初始 IMU 在地图中的水平原点。收到最后一个成功回执后继续零速观测，再执行 `StopMove` 并站立 2 秒，最终骨盆距目标 8.89 cm。导航控制器内部阈值为 0.10 m、0.15 rad。成功回执按下一次传感器采样记录，独立检查限值为 0.15 m、0.24 rad。首个回执采样时航向误差 0.162 rad，高于控制器判定时的内部门限。

## 数据与控制

1. **采集**　沿用[行走仿真](../walking/run.py)，用骨盆位姿跟踪建图采集路线。重放电机控制量得到 200 Hz 姿态。[传感器脚本](sensors.py) 每 5 ms 计算一次倒装雷达的射线与机身运动，在传感器坐标系内计算角速度和比力，量程 0.45–8 m，玻璃按未知处理。模拟扫描有距离噪声并保留帧内采样时间。该模型近似视场和扫描时序，未标定真实雷达的全部噪声与遮挡。
2. **建图**　[上游 FAST-LIO2](https://github.com/hku-mars/FAST_LIO/tree/cc3c9e8b1469b33b8072764d6db2348ed6dc597f) 使用 ROS 2 的 `/livox/lidar` 和 `/livox/imu` 独立估计运动。使用 Livox CustomMsg 的 `offset_time` 和固定的雷达至 IMU 外参。仅从初始静止加速度估计重力方向。在线 G1 PGO 节点读取 `/Odometry`、`/cloud_registered_body`，保存后再以关键帧离线重建。全程未注入里程计或预设漂移。
3. **自主导航**　[定位与任务驱动](navigation.py) 用另一轮实时模拟的雷达与 IMU 启动 FAST-LIO2。利用项目 FastLioOdomBridge 和点到平面 3D ICP 生成 `map → odom → base_footprint`，将实时去畸变点云投影为 `/scan`。Nav2 的地图服务、代价地图、行为树、NavFn A*、Regulated Pure Pursuit、速度平滑器和碰撞监控在隔离容器中运行。只向行走进程发送最终 `/cmd_vel`，定位失效或命令过期时停止。任务控制不读取仿真真值、建图路线或预录速度。
4. **执行**　沿用[官方 SDK2 的 LocoClient](https://github.com/unitreerobotics/unitree_sdk2_python/blob/65691c8a8bc53b98d3976dba4dbf9d5d20b2e7f5/unitree_sdk2py/g1/loco/g1_loco_client.py)，调用 `GetFsmId`、`SetVelocity`、`StopMove`。模拟服务在进程内使用官方 IDL 接收指令，状态为 500。50 Hz 速度更新交给 GR00T Balance 与 Walk，MuJoCo 以 200 Hz 积分。行走与传感器计算使用独立网络命名空间，ROS 容器使用 `--network none`。正式行走进程网络系统调用为零。
5. **复核**　[evaluate.py](evaluate.py) 在运行结束后读取真值，按首次采样的 IMU 位置和航向定义参考系，不做事后轨迹拟合。判定同时检查地图、ROS 数据时序、目标回执、实际请求及电机回放。定位误差描述名义机身估计，目标误差另按仿真骨盆核对，两者参考点略有不同。

这次结果仅覆盖单层静态实验室和已知起点。D435 融合、MPPI 与 STVL 配置另做了回归或体检，此视频使用[激光代价地图和 RPP](navstart/nav2_lab.yaml)。未接入真机固件、物理 DDS 网络或 Orin 板卡，未验证动态人群避障、全局未知起点重定位或实机制动。

## 复跑

需要 Linux x86-64、Docker、允许非特权用户创建网络命名空间的 util-linux、strace、EGL，以及[原行走与渲染环境](../README.md)所列的实验室场景、G1 网格、权重、锁定版本的宇树 SDK2 与 CycloneDDS。仓库不分发这些外部资源。构建脚本使用本地基础镜像 `nvgear/gr00t_wbc:latest`，测试时的镜像 ID 由 [build.sh](nav_image/build.sh) 校验。依赖准备阶段需要网络，正式仿真在断网环境内执行。

在仓库根目录运行，按本机安装位置设置绝对路径。使用独立目录安装 ONNX Runtime，避免改动现有 WBC 环境。试跑观察到 1.30.0 在长时间推理期间尝试连接遥测服务。正式复跑固定到单独验证的 1.22.1，并同时禁用遥测、隔离网络和核对系统调用。

```bash
export LAB_TWIN=/path/to/Lab_Digital_Twin
export UNITREE_SDK=/path/to/unitree_sdk2_python
export WBC_ROOT=/path/to/groot_wbc
export WBC_PY="$WBC_ROOT/.venv/bin/python"
export RENDER_PY=/path/to/render-env/bin/python
export ORT_DIR="$(mktemp -d)"
"$WBC_PY" -m pip install --only-binary=:all: --no-deps --target "$ORT_DIR" onnxruntime==1.22.1
D="$PWD/src/g1_nav_slam_backend/demo/lab/full"
bash "$D/nav_image/build.sh"
bash "$D/lio/prepare.sh"
bash "$D/run_full.sh"
```

已有仿真镜像和上游工作区时，指定 `ROS_IMAGE` 和 `LIO_WS` 可复用。构建时 `LIO_WS` 在容器内挂载为 `/lio`。若 CycloneDDS 不在行走环境中，另设 `CYCLONEDDS_HOME` 与 `CYCLONE_PYTHON`。地图和运行记录保存在脚本打印的新目录，视频在通过验收后单独渲染。

```bash
R=/path/to/g1-full.output
"$RENDER_PY" "$D/evaluate.py" --root "$R"
bash "$D/render_full.sh" "$R"
```

- `survey/pgo/` 包含优化轨迹、关键帧、回环历史和 `map_3d_pgo.pcd`。Nav2 需要 `grid/map.yaml` 与同目录的 `map.pgm`。
- `nav/` 包含规划与定位时间线、动作回执、SDK 调用、物理回放和断网审计。详见[步进协议](SIMULATION.md)。
- `metrics.json` 汇总本次复核结果。`film/g1_lab_full.mp4` 和 `film/preview.gif` 为渲染结果。ROS 的异步调度会影响导航用时、控制消息数量和最终停靠位置。
