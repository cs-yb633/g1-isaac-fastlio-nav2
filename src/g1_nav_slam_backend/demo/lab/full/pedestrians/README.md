# G1 如何应对横穿路线的行人

[原速视频 · 28.32 秒](https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/docs/media/g1_pedestrians.mp4) · [Nav2 回执](results/result.json) · [全身间隙和让行记录](results/demo.json) · [压力测试中的接触](results/stress.json)

[![三个不同方向的行人横穿 G1 路线，G1 等待后继续行走](../../../../../../docs/media/g1_pedestrians.gif)](https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/docs/media/g1_pedestrians.mp4)

G1 在[已建图的实验室](../README.md)接到一次 `NavigateToPose` 请求，地图系目标为 `(3.22 m, −0.25 m, 0 rad)`。三名行人各走一个来回，共六次穿过初始规划线。其中五次发生在 G1 前方，一次发生在它身后。G1 先后在三处减速、停下、重新迈步，最终返回 `SUCCEEDED`。

**连续折返时仍可能发生碰撞。** 初次测试中，一名行人折返时从侧后方碰到已停下的 G1。视频采用错开的出发时间、不同的步速和每人一次往返。使用最终导航参数恢复更密集的连续折返后，[另一次复测](results/stress.json)在仿真时刻 16.380 秒记录到青衣行人的右手与 G1 左腕接触，当即中止。前向监控不能保证停留位置在下一批行人到来时仍然安全。

## 视频中的三次让行

首页与本页视频沿用同一组仿真轨迹由 Blender Cycles 渲染：地面蓝线为 Nav2 当前规划，橙黄线为定位轨迹，绿色圆环为目标点；视频从第一条规划开始，末尾保留到达后约 1.9 秒（复跑渲染脚本默认输出的诊断版还会在左上角叠加在线 `/scan` 并在底部显示前进速度指令）。

| 行人 | 与让行相关的横穿时刻¹ | 本次让行累计全零指令 | 恢复后 1.5 秒内向前位移 | 与该行人的全程最近间隙 |
| --- | ---: | ---: | ---: | ---: |
| 橙衣 | 2.15 s | 1.0 s | 34.6 cm | 36.2 cm |
| 青衣 | 7.62 s | 0.9 s | 34.7 cm | 30.5 cm |
| 紫衣 | 13.49 s | 2.4 s | 22.5 cm | 18.3 cm |

¹ 按原速播放计算。行人中心线与第一条规划的交点决定横穿时刻。零指令期间机器人仍会调整平衡。第一次让行包括两段全零指令，最长一段为 0.6 秒。最接近时是 G1 的左手与紫衣行人的左前臂。

## 三次往返场景的结果

| 记录 | 从规划到回执 | 停让后恢复 | 最小间隙 | 回执时骨盆距目标 | 停稳后骨盆距目标 |
| --- | ---: | ---: | ---: | ---: | ---: |
| [首页视频](results/demo.json) | 26.4 s | 3 次 | 18.29 cm | 5.47 cm | 5.16 cm |
| [复跑](results/repeat.json) | 24.1 s | 3 次 | 20.58 cm | 6.47 cm | 6.07 cm |
| [集成复跑](results/integrated.json) | 25.3 s | 3 次 | 19.71 cm | 6.05 cm | 5.73 cm |

三次均未跌倒，也未发生足底与地面以外的场景接触。视频末帧的 0.06 米是定位估计到目标的距离，表中用仿真骨盆位置独立复核。ROS 2 的异步调度会改变起步和停车时间。这三次运行使用同一组行人轨迹，不能据此估计随机人流中的成功率。

## 感知与控制

- [行人模型](people.py)在首条前进指令超过 0.01 m/s 后启动各自的计时。三个步速依次为 0.74、1.10、0.80 m/s，出发延时为 0、0.55、3.15 秒。行人是带碰撞体的运动学模型，腿部按落脚点求逆运动学。启动后不会根据 G1 的位置改变轨迹。
- [传感器仿真](../sensors.py)每 5 ms 更新人体姿态与射线。视频这次运行使用 297 帧扫描、5,940 条 IMU 数据，FAST-LIO2 产生 294 组输出，98 次 3D ICP 校正全部通过。行人标签仅用于记录回波数，仿真坐标仅用于生成观测、绘图和离线验收。导航没有读取行人时刻表或人体真值。
- [Nav2 参数](nav2.yaml)在[基础配置](../navstart/nav2_lab.yaml)与[转向配置](../avoidance/nav2.yaml)上覆盖。全局规划使用静态地图，局部代价地图和碰撞监控读取实时激光。行人短暂占道时，控制器可等待 3 秒再进入故障恢复。减速区前伸 1.15 米，停车区前伸 0.78 米。这里展示的是停让与续行，持续占道后的全局绕行另见[推车实验](../avoidance/README.md)。
- [执行端](../step_sim.py)以 50 Hz 调用宇树 SDK2 的 `GetFsmId` 与 `SetVelocity`，结束时调用 `StopMove`。传输在仿真进程内模拟，GR00T 全身控制与 MuJoCo 物理仿真隔离运行。
- [验收脚本](verify_people.py)逐条核对速度与行走请求，检查每人双向横穿、雷达回波、至少两次停让后继续推进和最终回执。按电机控制量重放 7,340 个物理步，包含起止在内共 7,341 个时刻。距离基于碰撞几何体，每 5 ms 采样一次。它不覆盖采样间的连续扫掠体积，也不能替代真机避障验收。

## 复跑

按[实验室环境说明](../README.md#复跑)准备外部资源和环境变量，先完成无行人的建图与四点导航。以下命令从仓库根目录执行，`BASE` 指向该次完整运行目录。

```bash
D="$PWD/src/g1_nav_slam_backend/demo/lab/full"
BASE=/path/to/g1-full.completed
bash "$D/run_full.sh" --people-from "$BASE"
```

本次运行会新建目录，自动检查接触记录、命令链与目标回执。将脚本打印的路径填入 `R`，可重新计算 200 Hz 间隙并渲染。渲染依赖 EGL、MuJoCo、OpenCV、Pillow、DejaVu Sans 和带 libx264 的 FFmpeg。

```bash
R=/path/to/g1-full.crossing
"$WBC_PY" "$D/pedestrians/verify_people.py" --root "$R" --series "$R/clearance.npz"
bash "$D/pedestrians/render_people.sh" "$R"
```

成片与预览分别写入 `$R/media/pedestrians.mp4` 和 `$R/media/pedestrians.gif`。另可在同一隔离仿真环境中用 `bash "$D/run_full.sh" --people-stress-from "$BASE"` 复现密集折返。此模式改变三人的端点、速度、出发延时和折返次数，导航仍然只接收一个相同的终点。发生接触时程序以非零状态退出，并在新运行目录的 `nav/failure.json` 中保存第一处接触。
