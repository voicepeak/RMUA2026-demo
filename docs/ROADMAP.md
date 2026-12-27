# 飞行路线图

目标是用比赛允许的输入完成六段赛程和工厂巡检。日常工作只跟进 [当前任务](CURRENT.md)，每次用对应层级的证据判断进展。

| 阶段 | 需要回答的问题 | 主要代码 |
| --- | --- | --- |
| M0–M1 | 能否重现实验、稳定悬停，并识别传感器失效？ | [状态估计](../estimation/) · [控制](../control/) |
| M2 | 能否跟踪、制动并在换向时保持可控？ | [规划](../planning/) · [控制](../control/) |
| M3–M4 | 能否在线定位门、按序过门并跨种子完成第一段？ | [感知](../perception/) · [世界模型](../world_model/) |
| M5 | 能否处理动态障碍、工厂任务并完成全程？ | [巡检](../inspection/) · [评测](../evaluation/) |

以 [技术路线](flight/technical_strategy.md) 为准。比赛开发按 [轻量验收](flight/competition_first_acceptance.md) 推进，赛前再按 [完整里程碑](flight/flight_milestones.md) 复核。

[model_3300](model_3300/architecture.md) 可用于独立 VEL 场次，定位观测、推理和路线切换问题。使用外部航点或模拟输入的结果单独记录，不能代替 PWM 主线验收。
