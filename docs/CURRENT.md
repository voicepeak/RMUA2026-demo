# 当前任务

**开发入口** · [Demo main](../README.md) 已包含 `8938bae` 的 model_3300 运行代码和权重。PWM 是长期主线，3300 的 VEL 诊断独立进行。

## 当前实验 · OL1 六赛段离线重建（2026-12-30）

[交互三维图](evidence/ol1_reconstruction_20261230/index.html) · [场景 JSON](evidence/ol1_reconstruction_20261230/scene.json) · [复现、证据和限制](ol1_reconstruction.md)

两次起飞前采集 seed 123，新增 24 条工厂支路的 108 个组件。12 条主路与 363 个根节点的最大曲线偏差为 6.29 cm。471 项按局部 +X 偏移 10 m 后与静态 TriggerEnter 中心一一对应。未验证实际门心、后续队列、枢纽和工厂内部通路，未接入飞控。下一步用已有双目和轨迹核对 road1 根节点与触发区中心的区别。

## 前轮实验 · OL1 全路线离线采集（2026-12-29）

[采集方法与限制](ol1_routes.md) · [俯视图](evidence/ol1_routes_20261229/overview.png) · [坐标 CSV](evidence/ol1_routes_20261229/roots.csv) · [核对报告](evidence/ol1_routes_20261229/verification.json)

模拟器 12.0.0.5 在起飞前已生成 12 条路线、363 个组件根节点。5 个 seed 共 6 场逐项一致，历史 63 项完全匹配，新增 300 项。未发送飞行指令。模拟器正常退出有异常，最终场次读取稳定快照后由采集器终止自己的隔离子进程。坐标仅供离线对照，未确认实际门中心、后续队列或得分。下一步用已有记录核对 road1 前四个组件与可见门中心的偏差。

## 既有实验 · 手飞采集得分穿越点

按 [Ubuntu 操作说明](gate_survey.md) 在独立的本地 VEL 场次试飞 seed 123。先核对前 2–3 次加分、HUD 原图、前视双目和 IMU/GPS 轨迹，确认分数事件能否用于标记穿越位置。每次加分只作为候选，门中心和门序仍需另行验证。

Linux 合成联测使用真实 X11 截图和 Tesseract，ROS、位置与相机输入由替身提供。23 帧中识别到一次 0→1 变化，生成一行关联双目图像的候选。尚未在 Ubuntu NVIDIA 的 Noetic 与 UE4 环境实飞。场次产物在 `runs/gate_survey/`，不提交 Git。

## 3300 后续验证

建议先离线复核 **推理结束时，依赖过期传感器数据的速度指令是否仍会发出**。历史记录中，模拟推理延迟 150 ms 后，发布替身仍收到一条旧指令。

1. 用 [运行测试](../tests/unit/test_joint_probe_runtime.py) 中的替身固定输入，对照正常推理和延迟推理。
2. 从 [策略调度](../rl_policy/runtime/official_joint_probe.py) 跟到 [VEL 发布](../rl_policy/runtime/vel_output.py)，记录源时间、发布时刻、发布次数及退出状态。
3. 先复核已有时效要求，再验证正常指令能发出、过期指令被拒绝且有记录。此项可离线完成。

## 本次整理检查

Windows Python 3.11 下，3300、双目与门追踪相关的 40 项单测通过。两份模型的 SHA-256 与 [制品记录](model_3300/runbook.md#模型制品) 一致，CPU ONNX 使用合成输入连续推理 12 步，动作和隐藏状态均为有限值。全量测试在导入 Linux 专用的 `fcntl` 时中断。未重跑 ROS、UE4 或训练评测。

## 已知边界

- [本地模拟器历史记录](model_3300/results.md) 中，seed 123 使用外部航点、零门输入时曾进入 State2，在首次折返时失败。尚未证明跨种子自主穿门或完整赛程能力。
- [PPO 评测报告](https://github.com/voicepeak/ruma2026-PPO/blob/3c9ce686ca3f3076809cc8aa98578ce6958a7f1d/reports/2026-11-25-checkpoint-sweep-3300/README.md) 记录三门通过 285/384。该组场景已用于选模型，后续评测需另选种子。

[运行说明](model_3300/runbook.md) · [路线图](ROADMAP.md) · [仓库索引](REPOSITORIES.md) · [全部文档](README.md)
