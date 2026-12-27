# 关联仓库

在 [RMUA2026-demo](../README.md) 的 `main` 开发。其他仓库保留各自的 Git 历史，按问题查阅。单独克隆 Demo 也能用下表中的链接。

| 需要查什么 | 仓库与入口 | 本次接入版本 |
| --- | --- | --- |
| PPO 训练、评测、选权重 | [ruma2026-PPO](https://github.com/voicepeak/ruma2026-PPO) · [架构](https://github.com/voicepeak/ruma2026-PPO/blob/main/docs/architecture.md) · [训练入口](https://github.com/voicepeak/ruma2026-PPO/blob/main/scripts/train_joint.py) | `3c9ce68` |
| 自建仿真、物理校准、赛道生成 | [rmua2026-platform](https://github.com/voicepeak/rmua2026-platform) · [V2 方案](https://github.com/voicepeak/rmua2026-platform/blob/main/foundation/reports/v2_fast_plan_20261110.md) · [验收记录](https://github.com/voicepeak/rmua2026-platform/blob/main/foundation/reports/foundation_acceptance.md) | `dea2162` |
| 官方模拟器数据、地图和 ROS 接口 | [RMUA2026-re](https://github.com/voicepeak/RMUA2026-re) · [地图与路线](https://github.com/voicepeak/RMUA2026-re/blob/main/docs/02_maps_and_routes.md) · [适用范围](https://github.com/voicepeak/RMUA2026-re/blob/main/docs/20_final_acceptance.md) | `5f87053` |

## 本地布局

```text
rmua/
├── AGENTS.md
├── RMUA2026-demo/         日常工作目录
└── references/            按需查阅
    ├── ruma2026-PPO/
    ├── rmua2026-platform/
    └── RMUA2026-re/
```

从 Demo 根目录可以用 `git -C ../references/ruma2026-PPO rev-parse HEAD` 核对实际版本。跨仓库使用模型、数据或评测结果时，记录来源提交、制品校验值和评测条件。复现训练还需按 [运行说明](model_3300/runbook.md) 准备外部 HITSZ 环境。

日常进度只维护在 [当前任务](CURRENT.md)。参考仓库默认只读，需要改动时在对应仓库单独提交。
