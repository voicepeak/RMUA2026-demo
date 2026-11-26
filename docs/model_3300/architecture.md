# model_3300 文件与运行架构

`rl_policy/runtime/` 收纳 3300 在线代码。独立 VEL 场次沿用一个 Python ROS 节点，离线评测、导出和仿真运行分别启动。

## 代码位置

| 模块 | 职责 |
| --- | --- |
| [official_joint_probe.py](../../rl_policy/runtime/official_joint_probe.py) | 装配 ROS 输入、路线和模型，调度读数、爬升、对齐和策略接管 |
| [joint_observations.py](../../rl_policy/runtime/joint_observations.py) | 深度全景、双目门定位、输入张量、ONNX 推理与循环状态 |
| [centerline.py](../../rl_policy/runtime/centerline.py) | 世界 NED 航点投影、切向、里程和分段切换 |
| [gate_route.py](../../rl_policy/runtime/gate_route.py) | 世界坐标门观测类型、当前门和后继门 |
| [vel_output.py](../../rl_policy/runtime/vel_output.py) | VEL 租约、ROS 图核对、消息编码和发布 |
| [evidence.py](../../rl_policy/runtime/evidence.py) | 模型与路线哈希、动作记录、指令记录和场次摘要 |

ROS 适配和状态估计复用原有 `adapters/ros_noetic/` 与 `estimation/`。稀疏双目门检测留在 `perception/gate_geometry/`。模型放在 `rl_policy/policy/`，导出和评测分别使用 `rl_policy/pipeline/` 与 `rl_policy/evaluation/` 的现有入口。原 CLI 和三个原模块路径保留转发，实际实现都放在 `runtime/`。

## 运行时边界

```text
IMU/GPS/初始位姿 → 估计状态与历史位姿
LiDAR → 深度全景 ───────────────────────┐
前双目 + 历史位姿 → NED 门观测 → 门特征 ──┼→ ONNX → XYZ 速度
估计状态 + NED 航点 → 速度特征 ───────────┘
                    └→ 参考航向
起飞、对齐或模型动作 + 参考航向 → VelOutput → ROS VEL
动作、指令、摘要 → RunEvidence → 每场运行目录
```

ONNX 的输入为 `20×80` 深度图、14 维状态、6 维门特征和 192 维隐藏状态，输出三轴速度及下一步隐藏状态。入口把 XYZ 速度转换为 `(vx, vy, -vz)`，消息设置 `va=4`。策略在接管后按 100 ms 仿真时间调度。只有连续模式创建 VEL 发布者。

日志写入与控制循环同步。已有证据的目录会被拒绝复用。记录失败结束本场并释放发布者，已经发布的指令仍计入摘要。若摘要本身无法写入，入口通过标准输出和非零退出码报告故障。

## 后续控制工作

发布出口已经接收来源状态元数据。下一步用固定输入回放测量记录耗时和发布间隔，再验证发布前来源时效复查与持续失联处置。双目定位仍直接读取状态估计的锁、时钟和历史位姿，后续为其收敛查询接口时需保持时间语义。

运行命令和产物位置见 [运行与产物](runbook.md)。验证范围和既有场次见 [实验结果与审查记录](results.md)。
