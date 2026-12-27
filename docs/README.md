# 文档索引

日常从 [当前任务](CURRENT.md) 开始。需要看长期计划时查 [路线图](ROADMAP.md)，涉及外部依赖时查 [关联仓库](REPOSITORIES.md)。

## 开发与运行

| 目录 | 阅读入口 |
| --- | --- |
| [工程](engineering/) | [目录与产物](engineering/repository_layout.md) · [架构](engineering/architecture.md) · [数据归档](engineering/dataset_publication.md) |
| [飞行与验收](flight/) | [技术路线](flight/technical_strategy.md) · [轻量验收](flight/competition_first_acceptance.md) · [赛前复核](flight/flight_milestones.md) |
| [model_3300](model_3300/) | [运行说明](model_3300/runbook.md) · [在线架构](model_3300/architecture.md) · [结果与限制](model_3300/results.md) |

## 专题实验

[控制与通信](experiments/control/) · [状态估计](experiments/estimation/) · [感知](experiments/perception/) · [环境建模与规划](experiments/planning/) · [巡检](experiments/inspection/)

按主题在 `experiments/` 保存实验说明，在 [evidence/](evidence/) 保存精选证据。原始运行产物留在本地 `runs/`。

## 历史设计与实验

[历史基线](archive/current_baseline.md) · [历次问题与决策](archive/current_blockers.md) · [全部归档](archive/)

历史资料中的“当前”“下一步”、测试数和路径均对应各自记录时点。主仓场次清单和证据沿用原有路径。

- [完整重构设计 v1.0](archive/refactor_design_v1.0.md)：2026-10-19 设计提案，不等于已实现。
- [实施状态和逐轮记录](archive/implementation_status.md)：截至各记录时间的研发事实与实验边界。
- [验证记录](archive/validation_report.md)、[官方规则核对](flight/official_rules_review.md)、[接口核对](flight/official_interface_audit.md)：对应时间的证据。
- [历史 main 开发命令](archive/main_development_commands.md) · [工作区迁移](archive/workspace_migration.md)
- [控制观察](experiments/control/actuation_observability.md) · [双目基线](experiments/perception/stereo_geometry_baseline.md) · [联合规划](experiments/planning/joint_planner_online.md) · [巡检读表](experiments/inspection/meter_consensus.md)
- [历史 RL 训练归档](evidence/rl_training/24h_results.md)：旧 `rl_policy/evaluation/` 中的报告及五份结果数据已移到此处。
- [beta 分支文档入口](https://github.com/voicepeak/RMUA2026-demo/tree/beta/docs)：旧实现的交接和实验；历史原始数据可能仅保存在原开发机。

新结果应更新当前入口并链接具体证据；不要覆盖历史失败或将旧条件下的成绩升级为当前验收。
