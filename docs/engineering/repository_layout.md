# 仓库目录与产物

从仓库根目录进入各模块。自主飞行主线以 PWM 为核心，`alpha/` 和 `rl_policy/` 保存独立的实验实现与对照。每场 VEL 诊断和 PWM 实验使用各自的场景与控制入口。

## 全仓库目录

```text
RMUA2026-demo/
├── README.md / AGENTS.md   项目入口与协作约定
├── interfaces/            Python 数据契约、ROS 消息与服务定义
├── adapters/              ROS Noetic 传感器适配、实验与观察节点
├── estimation/            IMU/GPS、时钟和历史位姿
├── perception/            双目深度、门几何、视觉里程计及障碍感知
├── world_model/           占据、门地标与动态目标
├── planning/              任务、局部轨迹、速度边界及轨迹校验
├── control/               SE(3)、参考、混控、PWM、保护及独立 VEL 对照
├── inspection/            工厂巡检与读表相关模块
├── evaluation/            场次运行、数据采集、离线处理及度量
│   ├── seed_runner/       模拟器场次、配置冻结、清理与来源清单
│   ├── dataset_capture/   采集与归档
│   ├── diagnostics/      隔离诊断脚本
│   ├── pipeline/         离线处理流程
│   └── metrics/          读取场次记录的指标分析
├── configs/               默认配置、标定、实验协议和依赖锁定
├── deployment/            开发镜像、容器入口与部署说明
├── tools/                 环境、构建、启动、清理和宿主诊断脚本
├── tests/                 unit/、integration/、hil_sim/
├── alpha/                 比赛优先的实验实现、入口与迭代记录
├── rl_policy/             策略代码、历史桥、训练工具及冻结模型
│   ├── runtime/           model_3300 在线运行
│   ├── evaluation/        离线评测与旧启动路径
│   ├── pipeline/          训练运行器及导出脚本
│   ├── training/          训练配置和补丁
│   ├── bridge/            历史 C++ ROS 桥、航点及第三方运行库
│   └── policy/            随 Git 管理的代表性模型
├── docs/                  当前文档、历史报告及精选证据
│   ├── CURRENT.md         当前任务与下一步
│   ├── ROADMAP.md         飞行路线图
│   ├── REPOSITORIES.md    跨仓库入口
│   ├── engineering/       工程结构与数据管理
│   ├── flight/            技术路线、规则与验收
│   ├── model_3300/        3300 运行说明、架构和结果
│   ├── experiments/       按技术领域整理的实验记录
│   ├── archive/           历史基线、旧方案与交接
│   └── evidence/          版本化的小型实验清单及证据
└── runs/                  本地运行产物，Git 忽略
```

其他本地目录包括模拟器副本 `simulator/`、生成的 ROS 工作区 `.runtime_ws/`、下载的 `models/`、`datasets/`、虚拟环境和构建缓存。它们按实际安装与运行生成。容器内工作区路径与宿主所在盘符之间通过挂载映射。 [部署说明](../../deployment/README.md) · [环境入口](../../tools/enter_env.sh)

## 产物的位置

| 内容 | 位置与入口 |
| --- | --- |
| PWM 和主仓独立 VEL 实验的原始数据 | `runs/<run-id>/`。场次运行器生成清单，并记录配置、源码和输出。 [场次清单](../../evaluation/seed_runner/manifest.py) |
| model_3300 UE4 和 HITSZ | `runs/model_3300/ue4/<场次>/` 与 `runs/model_3300/hitsz/<评测>/`。 [运行命令](../model_3300/runbook.md) |
| RL 训练的新日志、周期报表及监督状态 | 默认 `runs/rl_training/`。已有旧布局的 checkout 默认续用老目录。外部训练环境的检查点仍由其 `RL/log_data/rl_pipeline/` 管理。 [输出目录约定](../../rl_policy/pipeline/README.md#runtime-artifacts) |
| alpha 原始记录 | `alpha/runs/` 和 `alpha/scoreboard.jsonl`。 [alpha 说明](../../alpha/README.md) |
| 可复查的结论与精选归档 | `docs/` 和 `docs/evidence/`。旧 RL 报表集中在 `docs/evidence/rl_training/`。 [文档索引](../README.md) · [历史训练报表](../evidence/rl_training/24h_results.md) |

每场原始数据沿用各入口生成的记录格式。引用结果时记录实际场次路径、代码版本、seed、配置、控制模式和首个失败原因。单测、离线回放、本地仿真和官方成绩分开列证据。

## 维护入口

- 改主线时，从对应领域模块和测试入口开始，当前阶段与验收见 [技术路线](../flight/technical_strategy.md) 和 [轻量验收](../flight/competition_first_acceptance.md)。
- 启动或构建环境时，先查 [工具入口](../../tools/README.md)、[部署说明](../../deployment/README.md) 和 [配置索引](../../configs/README.md)。
- 复盘按 [文档索引](../README.md) 找报告。已有主仓历史证据与实验协议沿用原路径，方便按旧场次引用。model_3300 的代码接入点见 [文件与运行架构](../model_3300/architecture.md)。

## 目录整理验证

2026-11-25 基于 `c9b40d8` 和本地 3300 改动整理。已核对迁移的六份旧 RL 报表，其中五份数据保持内容一致，历史报告只更新了模型链接。用临时目录验证训练工作进程和监督器共享产物路径，覆盖默认位置、旧状态续用及带空格的自定义路径，并检查停止脚本语法、文档链接和 Git 忽略规则。43 项相关单测通过。全量 Windows 入口仍在继承的 PWM 测试导入 `fcntl` 时中止。

本轮未启动训练、Docker 构建或 ROS 仿真。下一轮实际启动训练前，用所选目录核对 `STOP` 和最佳模型元数据，再记录首轮运行输出。
