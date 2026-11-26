# model_3300 实验结果与审查记录

## 2026-11-25 文件结构整理验证

基于 `c9b40d8` 和本地运行模块拆分。Windows Python 3.11 下 43 项相关单测通过。新旧在线入口的帮助参数一致，旧导入路径解析到同一实现，默认标定在仓库外作为工作目录时仍能加载。两类运行产物路径已核对均由 Git 忽略，本轮未启动 ROS Noetic、UE4 或 HITSZ 环境。相关回归见 [运行测试](../../tests/unit/test_joint_probe_runtime.py)。

## 本地 UE4 历史场次

The windowed official simulator (RMUA 12.0.0.5, seed 123) reached HUD score
30 with stereo gates and 31 with zero gate input in matched 78-second
tests. Both HUDs showed `State1` and `OutTime:0`. All 1,395 captured model
velocities matched the ROS payloads after Z conversion. An untimed run
with zero gate input passed the first stage and reached `State2` at score
64. It ended at the first turnaround after the reference heading changed
by about 180° while the aircraft was still moving at 8.2 m/s. Stage-specific
turnaround and factory meter tasks are pending. These runs used external
reference waypoints and are local simulator diagnostics.

## HITSZ val192 历史评测

On `val192`, `model_3300` passed three gates in 132/192 scenes and
the HITSZ `v12` reference passed in 61/192 scenes.

复现入口见 [运行与产物](runbook.md#hitsz-离线评测)。

## 2026-11-25 运行模块拆分验证

该轮基于 `c9b40d8` 做结构调整。Windows Python 3.11 下，43 项相关单测通过，包括 6 项运行边界回归。用同一组合成状态和 ROS 替身对照改动前后，只读与连续模式的 JSON 记录、消息内容和退出码一致。故障注入也验证了写入失败时会关闭发布者，并如实计入已经发送的指令。原 ONNX 在 CPU 上完成 12 步合成推理。全量 Windows 测试入口在继承的 PWM 测试导入 `fcntl` 时中止。未运行 ROS Noetic、UE4 或历史成绩场次。

## 2026-11-25 架构与复杂度审查

以下观察基于拆分前的提交。当前模块边界见 [文件与运行架构](architecture.md)。

源码基线为 `feature/model-3300-native-policy` 的 `c9b40d8`。UE4/AirSim、ROS master 和 Python `rmua_joint_ppo_probe` 分别运行。节点内的 ROS 回调提供传感器输入，主循环同步处理观测和推理。`GraphMonitor` 在单独线程查询 ROS 图，`ControlLease` 约束发布权。当时的模块路径现在保留为[兼容入口](../../rl_policy/evaluation/official_joint_probe.py)。

```text
UE4/AirSim ── 初始位姿、IMU、GPS ──→ FlightSensors → 估计状态 / PoseHistory
           ├── LiDAR ───────────────→ 20×80 归一化深度
           └── 前双目 ──────────────→ 配对 → 稀疏三角化 → NED 门观测 → 门目标
外部 NED 航点 + 估计位置 ───────────→ 中心线投影 → 路径特征 / 参考航向
深度、状态 14 维、门 6 维、隐藏状态 192 维 → CPU ONNX → XYZ 速度 / 新隐藏状态
连续模式：Beta 爬升 → 航向对齐 → 策略接管 → VelCmd → UE4/AirSim
只读模式：记录动作 JSONL 和摘要
```

- 中心线和门各维护一套进度。门分支只改变 6 维输入，并再做一次跨帧平滑。观测层有 0.5 秒有效期，目标层仍能持续送出旧门。配对器接受默认 5 ms 内的时差，稀疏检测要求时间戳相等。`--zero-gates` 保持双目处理并将输入清零，适合保持计算路径一致的对照。下一轮先固定单段中心线和零门对照，再量化门输入新鲜率、穿门结果与计算耗时，决定两级门状态是否值得保留。见 [观测](../../rl_policy/runtime/joint_observations.py)、[门目标](../../rl_policy/runtime/gate_route.py) 和 [稀疏检测](../../perception/gate_geometry/sparse_gate.py)。
- 多段中心线按固定 3 m 邻域切换。切换同时改变策略的目标速度方向和外部偏航参考，没有独立的制动或折返阶段。先验证单段和终止边界，再单独定义折返场景。见 [中心线](../../rl_policy/runtime/centerline.py) 和 [控制入口](../../rl_policy/evaluation/official_joint_probe.py)。
- 连续入口在同一函数内处理起飞、调度、诊断日志和发布。ROS 图检查覆盖发布者和话题，状态快照与发布之间仍缺少本分支的来源时效复查，持续缺 IMU 或 LiDAR 只有跳过行为。优先核对已有 VEL 发布检查的复用边界，验证中途失联如何产生有界且可见的结果。见 [连续入口](../../rl_policy/evaluation/official_joint_probe.py) 和 [已有 VEL 实验](../../adapters/ros_noetic/vel_experiment.py)。

本次只做源码审查和离线验证，未重跑 ROS、UE4 或 CUDA `val192`。Windows Python 3.11 下，27 项相关双目和门追踪单测通过，另有 10 项分支单测在只模拟 `fcntl` 导入且禁止调用锁的条件下通过。仓库 ONNX 哈希与[模型制品记录](runbook.md#模型制品)相符，CPU 上 12 步合成输入推理输出有限值。合成检查复现了末次观测在 10.0 秒、到 11.0 秒仍有非零门输入，2 ms 双目时差配对成功后无检测结果，以及距共享端点 2.9 m 切段时方向突变 180°。在模拟 ROS 环境中，将推理延迟固定为 150 ms，发布替身仍收到一条基于旧状态的速度指令，入口返回成功。下一轮可在冻结配置的离线回放中量化观测时效和发布间隔，再决定是否进行独立 VEL 场次。
