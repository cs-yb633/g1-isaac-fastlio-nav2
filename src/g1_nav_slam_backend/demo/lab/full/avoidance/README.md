# 一辆推车挡住了 G1 的路

[原速视频 · 28 秒](https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/docs/media/g1_cart.mp4) · [Nav2 回执](results/result.json) · [定位与步态](results/metrics.json) · [避障验收](results/avoidance.json)

[![橙色推车移入通道，Nav2 重新规划，G1 从右边绕行到达目标](../../../../../../docs/media/g1_cart.gif)](https://raw.githubusercontent.com/cs-yb633/g1-isaac-fastlio-nav2/main/docs/media/g1_cart.mp4)

在 [Lab Digital Twin 的完整建图实验](../README.md)中，实验室内没有推车。这里复用那次 FAST-LIO2 建图、回环优化后导出的 PCD 和 5 cm 栅格。重新启动 G1、FAST-LIO2 和 Nav2，推车起初停在侧面，雷达从第一帧就能看到它。

任务只发一次 `NavigateToPose`，目标为地图系 `(3.30 m, −0.85 m, −0.28 rad)`。没有中间航点。收到首条前进速度大于 0.01 m/s 的命令后，[仿真推车](cart.py)等待 0.4 秒，用 2 秒横移 1.83 米后停住。推车按给定运动学轨迹移动，G1 由闭环控制和动力学驱动。

## 读懂画面

白色虚线保留出发时的路线，蓝线显示最近一条 Nav2 全局规划，黄线显示 G1 的在线定位轨迹，绿圈是目标。左上角叠加实际发布给 Nav2 的激光点和静态栅格。橙色矩形是回放时画出的车体轮廓。

| 视频时间 | 发生了什么 |
| --- | --- |
| 0.0 秒 | 初始路径离推车约 1.34 米，其中 66.5 厘米将被停下的推车占据。 |
| 0.5–2.5 秒 | 推车横移到路中央。移动期间，仿真雷达有 5,327 个有效回波来自推车。 |
| 2.3–4.8 秒 | 新路线先从右侧绕行，短暂切换到左侧，随后稳定选择右侧。 |
| 13.2 秒 | 左肩碰撞体与车盖之间出现全程最小间隙 53.7 厘米。 |
| 26.1 秒 | Nav2 返回 `SUCCEEDED`。画面中的 0.05 米是定位估计距目标的距离。 |

## 三次独立运行

| 记录 | 从首条规划到回执 | 最小间隙 | 回执时估计距目标¹ | 回执时骨盆距目标 | 停稳后骨盆距目标 |
| --- | ---: | ---: | ---: | ---: | ---: |
| [首页视频](results/avoidance.json) | 26.1 s | 53.7 cm | 4.97 cm | 5.63 cm | 7.02 cm |
| [复跑](results/repeat.json) | 30.4 s | 53.8 cm | 5.64 cm | 6.30 cm | 8.26 cm |
| [集成复跑](results/integrated.json) | 24.2 s | 54.4 cm | 8.35 cm | 8.80 cm | 9.68 cm |

¹ 此列按在线估计位姿到目标的平面距离计算。右侧两列使用仿真骨盆真值。三次均从右侧绕过，无推车接触、无跌倒、无其他非足底场景接触。ROS 2 的异步调度会影响规划切换和到达时间。

## 如何验证绕行

1. **感知与定位**　[传感器仿真](../sensors.py)按 5 ms 的采样时刻更新推车和激光射线，随帧发送点云与 IMU。几何体标签仅用于离线统计。视频这一轮收到 294 帧扫描与 5,880 条 IMU，FAST-LIO2 产生 291 组输出，97 次 ICP 校正全部通过。
2. **规划与控制**　[导航程序](../navigation.py)把实时去畸变点云投影为 `/scan`，让 Nav2 更新局部和全局代价地图。NavFn A*、Regulated Pure Pursuit、速度平滑器和碰撞监控产生最终速度。车体位置、仿真真值与原先的采集轨迹均未作为规划输入。视频中 21 条规划均来自 Nav2。
3. **行走**　[官方 SDK2 接口适配](../../walking/sdk_adapter.py)以 50 Hz 调用 `GetFsmId` 与 `SetVelocity`，最后调用 `StopMove`。传输端在进程内模拟，速度指令交给 GR00T 全身控制。MuJoCo 以 200 Hz 积分。仿真进程与 ROS 容器采用隔离网络，正式行走进程的网络系统调用为零。
4. **验收**　[复核脚本](verify_avoidance.py)逐段检查初始路线与最终车位相交、停车后出现和实际通过方向一致的绕行规划、骨盆从车前运动到车后、Nav2 成功回执及停稳误差。程序按原物理参数重新积分电机控制量，逐帧核对记录状态。另在模型副本上用 MuJoCo 原生 GJK 计算 52 个 G1 碰撞体和 7 个推车碰撞体间的距离。视频这一轮共检查 7,281 个时刻，包含首尾。

最小间隙是每 5 ms 采样的碰撞几何体间距。这个实验覆盖已知起点、单辆推车横移后停车的场景，无法据此推断连续扫掠体积、动态人群通行或实机制动性能。

## 复跑

先按[完整建图与四点导航](../README.md#复跑)准备依赖和环境变量并完成一次运行。保留该次运行的建图数据、场景文件、网格链接与地图。在仓库根目录执行以下命令，将 `BASE` 改为上次脚本输出的目录。

```bash
D="$PWD/src/g1_nav_slam_backend/demo/lab/full"
BASE=/path/to/g1-full.completed
bash "$D/run_full.sh" --cart-from "$BASE"
```

脚本会创建独立输出目录，自动生成 `metrics.json` 和 `avoidance.json`。仅推车场景加载[补充配置](nav2.yaml)，将控制频率对齐到 10 Hz，使用 5 Hz 全局代价地图，并调整 RPP 的转向加速度参数。原有速度平滑与碰撞监控配置保持不变。无参数执行仍运行建图与四点任务。

重新核验或渲染时，将 `R` 设为**这次避障运行**的输出目录。核验使用与物理进程一致的 MuJoCo 3.3.4 环境，渲染需要 EGL、OpenCV、Pillow、DejaVu Sans 及支持 libx264 的 FFmpeg。

```bash
R=/path/to/g1-full.cart
"$WBC_PY" "$D/avoidance/verify_avoidance.py" --root "$R" --series "$R/clearance.npz"
bash "$D/avoidance/render_avoidance.sh" "$R"
```

成片保存在 `$R/media/avoidance.mp4`，预览保存在 `$R/media/avoidance.gif`。原速片保留从首次规划到到达后约 1.9 秒的连续记录，预览以 2 倍速播放同一段。摄像机切换和地面路线均为离线叠加。
