# OL1 六赛段三维重建 · 2026-12-30

[交互地图](evidence/ol1_reconstruction_20261230/index.html) · [场景 JSON](evidence/ol1_reconstruction_20261230/scene.json) · [前一轮主路采集](ol1_routes.md) · [Issue #3](https://github.com/voicepeak/RMUA2026-demo/issues/3)

直接用浏览器打开本地 `index.html`。从 GitHub 查看时先下载原文件。数据已嵌入，打开后无需联网。选择段号查看进出枢纽的两条主路，或在右侧单独检查一条路。拖动旋转，滚轮缩放，按 Shift 拖动平移。可切换根节点与静态 TriggerEnter 中心、轮换工厂特写。默认显示高度放大两倍，取消勾选可恢复等比例。所有坐标均为 UE 世界坐标，单位米，Z 轴向上。

## 覆盖范围

两次独立加载 OL1 后，主路 363 项与[已核对的 CSV](evidence/ol1_routes_20261229/roots.csv)逐项相同。另读到 24 组 SideTrackConfigs 的 108 个根节点，两个场次完全一致。支路只验证了 seed 123。12 条主路样条合计 7,591.084 m，含本赛程未选用的路线。471 项包含不同用途的组件，不能换算为分数。

| 段 | 进枢纽 → 出枢纽 | 两条主路样条长之和（m） | 枢纽端点直线距离（m） | 巡检支路候选 |
|---|---|---:|---:|---|
| 1 | R1 → R3 | 1307.549 | 147.527 | 无 |
| 2 | R3 → R5 | 1209.120 | 151.492 | 无 |
| 3 | R5 → R8 | 1209.960 | 85.363 | 无 |
| 4 | R8 → R12 | 1284.139 | 139.635 | R8 |
| 5 | R12 → R10 | 1308.140 | 143.856 | R12、R10 |
| 6 | R10 → R7 | 1340.882 | 157.864 | R10、R7 |

表中长度没有加枢纽连接和巡检绕行。依据[仓库规则表](../configs/official_rules_baseline.json)和[任务记录](archive/refactor_design_v1.0.md)组合赛段。只有第一段的 32→0、0→29 与本次起飞前队列直接对上。其他方向按几何推断。支路 I/O 随行驶方向反转，靠近工厂的一端取静态范围中心距离较短者。图中保留完整主路，未假设巡检时所有主路组件都有效。虚线仅标识两端缺口，工厂内部和支路接驳没有插值补齐。

## 几何核对

- 从 [RE 5f87053 的地图表](https://github.com/voicepeak/RMUA2026-re/blob/5f870537c3118372aad6a7045ce2a3f493fdcbd4/artifacts/maps/maps_summary_all.json) 读取位置、进出切线和偏航，按三次 Hermite 曲线重建 12 条主路。每跨 256 等分估算长度，逐跨查找最近点再局部细化。没有用采集点调曲线。363 个主路根节点的最大最近距离为 6.29 cm，索引递增均从枢纽指向外端。该误差只衡量点与曲线的吻合程度。
- 各根节点沿四元数给出的局部 +X 方向前移 10 m，在同一条样条内匹配 [platform dea2162 静态 TriggerEnter 表](https://github.com/voicepeak/rmua2026-platform/blob/dea2162bd9cb18a7c962828121f42eb1a707a548/foundation/asset_analysis/OL1_road_box_volumes_candidate.json)。471 项一一对应，最大中心差约 0.12 mm。静态表与运行时数据源于同一地图，未实测门洞中心、实际触发时刻、净空或碰撞通道。工厂与端口范围同样来自 platform 的静态候选表。
- JSON 中 `routes` 按 RouteIndex 编号，`sides` 按样条名保存。各数组从索引 0 开始。`roots` 为实测根节点，`enter` 为按上述偏移计算的静态中心候选。主路姿态另见原 CSV，支路四元数按 xyzw 保存。`stages` 区分主路索引、巡检分支和枢纽缺口。地图仅供离线分析，未接入比赛控制。

## 重跑与限制

采集基线 `31e2fc8` 加 [d592944 的采集器](../tools/diagnostics/ol1_routes.py)。官方模拟器 12.0.0.5、OL1、seed 123、[项目传感器配置](../configs/simulator_settings.json)、Noetic 隔离容器和 NullRHI。两次均在 Pending1、0 分时读取，无 PWM、VEL、手飞、阶段或位置干预。沿用上一轮子进程结束方式，稳定读取后由采集器发送 SIGKILL，未验证模拟器正常退出。主路和支路快照的哈希及外部输入哈希保存在场景文件中。

在 Demo 根目录执行下列命令。参考仓库放在同级目录，版本见[仓库索引](REPOSITORIES.md)。原始快照只保存在本地。如需另行复采，按[采集说明](ol1_routes.md)用新版脚本启动两次 seed 123，并替换最后两个目录。

```bash
python3 tools/diagnostics/reconstruct_ol1.py \
  --re ../RMUA2026-re --platform ../rmua2026-platform \
  --out "runs/route_survey/reconstruction-$(date +%s)" \
  runs/route_survey/seed*-{TODnhX,89zWxo}
python3 -m unittest tests.unit.test_ol1_routes tests.unit.test_ol1_reconstruction -v
```

7 项相关单测通过。Chrome 无头检查覆盖 6 个赛段、12 条单路、工厂和枢纽特写、位置切换及窄屏显示。未跑全量单测、飞行闭环或官方评测。下一步用已有 road1 双目和轨迹比较根节点与 TriggerEnter 两种位置假设，再决定后续枢纽和工厂接驳的验证办法。
