# 文档索引

## 当前入口

- [全仓库目录与产物](repository_layout.md)
- [技术路线与研发原则](technical_strategy.md)
- [当前代码与证据基线](current_baseline.md)
- [飞行里程碑](flight_milestones.md)
- [当前卡点与决策](current_blockers.md)
- [比赛线轻量验收](competition_first_acceptance.md)
- [model_3300 运行与产物](model_3300/runbook.md) · [代码架构](model_3300/architecture.md) · [结果](model_3300/results.md)

## 历史设计与实验

历史资料中的“当前”“下一步”、测试数和路径均对应各自记录时点。主仓场次清单和证据沿用原有路径。

- [完整重构设计 v1.0](refactor_design_v1.0.md)：2026-10-19 设计提案，不等于已实现。
- [实施状态和逐轮记录](implementation_status.md)：截至各记录时间的研发事实与实验边界。
- [验证记录](validation_report.md)、[官方规则核对](official_rules_review.md)、[接口核对](official_interface_audit.md)：对应时间的证据。
- [历史 main 开发命令](main_development_commands.md) · [工作区迁移](workspace_migration.md)
- [控制观察](actuation_observability.md) · [双目基线](stereo_geometry_baseline.md) · [联合规划](joint_planner_online.md) · [巡检读表](meter_consensus.md)
- [历史 RL 训练归档](evidence/rl_training/24h_results.md)：旧 `rl_policy/evaluation/` 中的报告及五份结果数据已移到此处。
- [beta 分支文档入口](https://github.com/voicepeak/RMUA2026-demo/tree/beta/docs)：旧实现的交接和实验；历史原始数据可能仅保存在原开发机。

新结果应更新当前入口并链接具体证据；不要覆盖历史失败或将旧条件下的成绩升级为当前验收。
