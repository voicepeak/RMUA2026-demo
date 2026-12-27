# 配置与实验协议

- [simulator_settings.json](simulator_settings.json) 保存模拟器与传感器设置，[simulator_baseline.json](simulator_baseline.json) 记录基线。
- [development.yaml](development.yaml) 和 [competition.yaml](competition.yaml) 分别面向开发和比赛入口。[official_baseline.yaml](official_baseline.yaml) 记录模拟器接口和候选输入，[official_rules_baseline.json](official_rules_baseline.json) 记录规则基线。
- [evaluation_contracts.json](evaluation_contracts.json) 记录评估契约。带主题或日期的实验配置随对应场次引用。
- Fast Foundation Stereo 的模型配置和运行依赖锁文件也在本目录。实际下载的权重与运行环境使用独立本地目录。

按历史场次复现时，先核对记录所引用的配置与版本。目录关系见 [仓库目录与产物](../docs/engineering/repository_layout.md)。
