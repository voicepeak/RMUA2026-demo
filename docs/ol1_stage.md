# 本地 RMUA 12.0.0.5 第一段诊断 · 2026-12-30

[阶段切换日志](evidence/ol1_stage_20261230/states.txt) · [切换前](evidence/ol1_stage_20261230/state1.png) · [切换后](evidence/ol1_stage_20261230/pending2.png) · [两场指标及输入哈希](evidence/ol1_stage_20261230/metrics.json) · [模拟器碰撞和超时设置](evidence/ol1_stage_20261230/game_config.json)

seed 123 的独立 VEL 诊断从 R1 飞到 R3，HUD 从 State1 的 63 分变为 Pending2 的 64 分。模拟器日志记录 ChangeState 1 → 2，时间差与 HUD 的 177.459 s 相符，距 180 s 限时仅余 2.541 s。没有继续飞第二段。预录路线仅用于开发对照，未获得正式评测结果，不作 PWM 或自主感知里程碑通过证据。

| seed | 模式 | HUD | 进度 | 用时 | 首个问题或限制 |
|---|---|---:|---|---|---|
| 123 | PWM 出发探针 | [0](evidence/ol1_stage_20261230/pwm.png) | Pending1 | 18 s 墙钟 | 按设计在起点保护范围内结束，未开始计时 |
| 123 | 独立 VEL 路线诊断 | 64 | Pending2 | 177.459 s 阶段计时 | 仅剩 2.541 s 余量 |
| 456、789、42、2026 | 未跑 | — | — | — | 暂无跨种子证据 |

![第一段估计轨迹高度与速度](evidence/ol1_stage_20261230/vel-123-20261230-152710-GXNd.png)

## 场次条件

- Demo `df4318a` 加本地工作区，ROS Noetic、1280×720、NVIDIA Vulkan、项目 [simulator_settings.json](../configs/simulator_settings.json)。两场分别使用只读模拟器挂载、独立隔离容器和 ROS master，未覆盖碰撞或超时设置。HUD 只存图复核。第一次容器启动时 Python 缺 rospkg，未进入控制，保留目录 `runs/ol1_stage/pwm-123-20261230-152517-3Scj`。后改用容器内 /usr/bin/python3。
- `runs/ol1_stage/pwm-123-20261230-152528-2rjY` 使用现有 80 Hz PWM 出发探针和起飞前静止初始化。发出 1245 条命令，无故障。估计前移 0.83 m、上升 0.98 m。原有起点 1.8 m 位置边界和 4 m/s 速度保护不变。
- `runs/ol1_stage/vel-123-20261230-152710-GXNd` 使用[预录根节点](ol1_reconstruction.md)、[自动开口和曲率计时器](ol1_speed.md)，20 m/s 规划上限、1.15 m/s² 加速度预算。叠加竖直参考 2.9 m/s 与 1.12 m/s² 前后向制动约束。独立自动 VEL 诊断用 IMU/GPS 估计在曲线上投影，叠加位置反馈，机体系水平指令限 18 m/s、竖直限 3.25 m/s、偏航角速度为零。沿用传感器时效、控制租约、ROS 图与输入审计、双目新鲜度、倾角 0.35 rad、角速度 1 rad/s、估计水平 22 m/s、竖直 4 m/s 保护，另设偏离路线 3.5 m 退出。未用 debug 真值。另行只读采样一次 end_goal，未供控制。
- 7356 条 VEL 指令，186.76 s 控制墙钟包含离开起点前和切段后的时间。估计峰速 14.89 m/s，按日志折线估算航程 1495.59 m。63 个根节点最近时刻严格递增，最远一次 0.739 m，其中 52 个在 0.5 m 内。HUD 分数与过点距离分开统计，未将 64 分解释为 64 个门。
- 全部原始轨迹、HUD、双目及模拟器日志保存在本地场次目录。首场 VEL 的脚本副本随原始日志保留。单测发现采样未包含精确终点，末项参考速度约 0.000036 m/s。飞行后已补终点采样、轨迹 epoch 和健康字段，并增加缺少消息工作区时的临时构建。38 项相关测试、脚本语法、容器内临时消息构建与导入通过。修改后未再飞，未跑全量测试。

## 重跑

本机需 X11、NVIDIA、Docker 和已有的 rmua-gate-survey:vulkan 镜像。每条命令单独启动一场。脚本仅供本地开发。

```bash
bash tools/diagnostics/ol1_stage.sh /path/to/simulator_12.0.0.5 pwm 123
bash tools/diagnostics/ol1_stage.sh /path/to/simulator_12.0.0.5 vel 123
```

[启动器](../tools/diagnostics/ol1_stage.sh) · [独立路线诊断](../tools/diagnostics/stage1_vel.py)。下一步先固定配置复测 seed 123 和 42 的切段时间与最小余量。规划移交 PWM 需要另行验证赛段飞行监督和制动能力。
