# G1 交互式步进仿真

本服务加载与 walking 示例相同的 G1、完整实验室场景和 GR00T 预训练策略。上游控制器执行 200 Hz 的 MuJoCo 物理步和 50 Hz 的策略更新。每 20 ms 按项目限速校验请求，通过项目 LocoCommandSink、UnitreeLocoBackend 和锁定的官方 SDK2 LocoClient 调用模拟服务。进程内 ClientStub 只接受 7001（读模拟状态 500）和 7105（速度指令）。SDK 不创建 DDS 通道，不向网卡或真机发送数据。该进程只接收速度，无地图、任务目标或参考路线输入。

## 启动与自测

在已配置 walking 示例依赖的宿主机定位到本目录。需要设置 WBC_ROOT、UNITREE_SDK、SCENE 指向上游环境、锁定的官方 SDK2 Python 源码以及带 G1 的 lab_full 场景 XML，保留场景的 meshes 目录。路径使用绝对路径。可通过 WALKING_DIR、NAV_WS、WBC_PY、CYCLONEDDS_HOME、CYCLONE_PYTHON 指定不同的依赖位置。启动环境需要 strace。

```bash
export WORK=$(mktemp -d)
bash start_sim.sh > "$WORK/server.log" 2>&1 &
server=$!
timeout 60 python3 check_sim.py "$WORK"
wait "$server"
cat "$WORK/verify_step.json"
```

自测只用于新的独立仿真。它先静置 5 秒，再采集 2 秒静止窗口，执行两次前进与暂停，最终停止并记录。正式运行时用一个导航客户端代替 check_sim.py，仿真进程与客户端共享 WORK。容器中使用与宿主机相同的用户身份或匹配的文件权限。

## 协议

服务端就绪后创建两个 FIFO。客户端先以写模式打开 request.fifo，再以读模式打开 response.fifo，全程保持两者打开。每条请求写一行 JSON，换行并刷新后读取一行 JSON。steps 取 0 到 10000 之间的 4 的倍数，默认 20。命令顺序为机体前进 m/s、向左 m/s、逆时针偏航 rad/s。

| 请求 | 行为 |
|---|---|
| `{"steps":0}` | 查询，不推进 |
| `{"cmd":[0,0,0],"steps":1000}` | 站立 5 秒，用于消费初始落地和稳定过渡 |
| `{"cmd":[0.2,0,-0.1],"steps":20}` | 推进 0.1 秒，五次策略更新 |
| `{"cmd":[0,0,0],"steps":20}` | 暂停行走并保持平衡，之后可再次移动 |
| `{"stop":true,"steps":400}` | 调用 StopMove，继续站立 2 秒，保存记录并退出 |

仿真只在收到请求后前进。等待下一条请求时仿真时间冻结。单条长请求代表其整个时段持续刷新速度。失去客户端后服务退出，本接口不模拟网络传输或真实控制器的时延。终止请发送显式 stop，以便完成记录审计。

正常答复包含 t（秒）、qpos（36）、qvel（35）、frames、unexpected_contact、fallen。frames 按每 5 ms 一个 qpos 排列，不含上一条请求的末帧，非空时最后一帧等于 qpos。第 i 帧（从 0 起）时间为 t − (steps − 1 − i) × 0.005。qpos 前七项为世界坐标 xyz、四元数 wxyz。unexpected_contact 是累计的非足底场景接触名称对，fallen 表示骨盆是否曾低于 0.48 m。格式错误返回含 error 的对象。

答复中的 `motion_trigger` 用于同步[行人](pedestrians/README.md)或[推车](avoidance/README.md)的物理步与激光采样。首次收到前进速度大于 0.01 m/s 的指令后开始计时，此前为 `null`。推车场景还保留了 `cart_trigger`。这些字段只送给传感器仿真，导航客户端收到扫描完成的序号并读取点云与 IMU。

行人场景若发生非足底场景接触或跌倒，物理进程在该步发出停止指令，写入 `nav/failure.json` 并以非零状态退出，不再推进站立阶段。

## 记录

walk.npz 保留 walking 示例的时间、位置、速度、速度命令、接触、里程和电机控制量。progress 为骨盆累计 XY 路径长度，reference 为空，initial_qpos 为第一物理步之前的状态。每个 50 Hz 记录的 cmd 表示该周期接受的 SDK2 速度。requests.jsonl 是输入请求，walk.rpc.jsonl 是内部 SDK2 调用，walk.json 汇总速度、里程、接触和停止时刻。verify_step.json 在最终应答后生成。核验程序检查逐条速度限值、SDK2 指令、网络系统调用以及从记录的 200 Hz 电机力矩再积分得到的状态误差。导航任务结果需由客户端单独判定。
