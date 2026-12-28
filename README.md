# RMUA 自主无人机

从 [当前任务](docs/CURRENT.md) 开始。日常开发只用 `main`。本仓负责从传感器输入到飞行控制的集成、测试和部署。

| 要做的事 | 直接入口 |
| --- | --- |
| 找代码、配置、测试和运行产物 | [目录与产物](docs/engineering/repository_layout.md) |
| 手飞采集得分穿越点 | [Ubuntu 启动与按键](docs/gate_survey.md) · [轨迹与 HUD 分析](evaluation/gate_survey/analysis.py) |
| 复核 model_3300 的 VEL 诊断 | [运行说明](docs/model_3300/runbook.md) · [在线代码](rl_policy/runtime/) · [历史结果](docs/model_3300/results.md) |
| 推进 PWM 飞行与赛程 | [路线图](docs/ROADMAP.md) · [比赛线验收](docs/flight/competition_first_acceptance.md) |
| 查训练、仿真或地图数据 | [关联仓库](docs/REPOSITORIES.md) |
| 查专题实验或历史记录 | [文档索引](docs/README.md) |

## 本地检查

在仓库根目录运行以下命令。它使用模拟输入，无需启动 ROS 或模拟器。

```bash
python -m unittest tests.unit.test_joint_observations tests.unit.test_joint_probe_runtime
```

更大范围的检查见 [便携测试入口](tools/run_portable_tests.py)。部分测试依赖 Linux 的 `fcntl`。飞行结果需另行验证。

开发前核对 [协作约定](AGENTS.md)。默认开发镜像只读。工程以 2026 赛题为参考，后续赛季按最新官方规则复核。
