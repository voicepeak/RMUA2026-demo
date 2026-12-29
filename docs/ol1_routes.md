# OL1 检测门候选坐标 · 2026-12-29

[363 项坐标 CSV](evidence/ol1_routes_20261229/roots.csv) · [逐场及逐路核对 JSON](evidence/ol1_routes_20261229/verification.json) · [Issue #3](https://github.com/voicepeak/RMUA2026-demo/issues/3)

本地官方模拟器 12.0.0.5 在 OL1 起飞前已创建全部 12 条路线的计分组件。独立启动 6 次（123 两次，456、789、42、2026 各一次），每次均在 `Pending1`、分数 0 时采集。363 个根节点的位置、四元数、缩放和各路初始队列逐项相同。对照历史 road1 和 road3 的 63 项，缺失、重复、多余均为 0，最大位置差 0 cm、姿态角差 0°、缩放差 0。其余 **10 条路线新增 300 项**。

![OL1 全部组件按路线分组的俯视图](evidence/ol1_routes_20261229/overview.png)

| RouteIndex | 样条 | 组件数 | RouteIndex | 样条 | 组件数 |
|---:|---|---:|---:|---|---:|
| 1 | 1_1 | 33 | 7 | 1_2 | 33 |
| 2 | 2_1 | 31 | 8 | 6_2 | 30 |
| 3 | 3_1 | 30 | 9 | 5_2 | 26 |
| 4 | 4_1 | 32 | 10 | 4_2 | 31 |
| 5 | 5_1 | 28 | 11 | 3_2 | 29 |
| 6 | 6_1 | 29 | 12 | 2_2 | 31 |

- 按 `(route_index, index)` 查询。路线从 1 开始，组件从 0 开始。CSV 使用 UE 世界坐标厘米，四元数 xyzw，缩放无量纲。图以米为单位。每条路线的索引 0 靠近枢纽，最大索引的根节点与对应静态样条起点的最大距离为 0.0072 cm 以内。同路相邻点间距 20.55–21.81 m。
- 只有 road1 和 road3 的初始队列非空，分别为 32→0、0→29。按[任务要求](flight/requirements.md)及[状态切换函数的静态记录](https://github.com/voicepeak/RMUA2026-re/blob/5f870537c3118372aad6a7045ce2a3f493fdcbd4/artifacts/rea/followup_state.c#L454-L724)，六段的路线参数依次为 1→3、3→5、5→8、8→12、12→10、10→7。旧[静态重建方案](https://github.com/voicepeak/rmua2026-platform/blob/dea2162bd9cb18a7c962828121f42eb1a707a548/foundation/reports/v2_stage_route_manifests_20261110.md)采用了不同的后段组合。本次保留全部 12 条原始编号，没有用任一假设重排其余 10 条的组件。
- 363 是全图不同组件根节点的数量。未验证可见门洞中心、触发平面、有效净空、工厂衔接、后续阶段实际过门顺序或得分。另有 12 个命名为 `*_Gate` 的实体，未并入此表。仅用于离线评估，禁止作为比赛控制输入。未测 OL2–OL12。

## 复采

在 Demo 根目录使用本机 Docker 镜像 `rmua-gate-survey:vulkan`（Noetic，本次镜像 ID 为 `sha256:dd9f7fbf868b25f1249d1b44d8517151d1a1ade422ad9a648c628a519dab2192`）。不需要手飞、Xorg 或 GPU。省略种子时默认独立采两次 123。

```bash
sim="$HOME/.local/share/rmua-local-archive-20261228/RUMA-by-helinjun/main/simulator/simulator_12.0.0.5"
bash tools/collect_ol1_routes.sh "$sim" 123 123 456 789 42 2026
```

每场产生独立的 `runs/route_survey/seed*/` 目录，包含原始 `routes.json`、启动及 ROS 日志、镜像 ID、基线提交和启动脚本摘要。以下命令对本次原始数据重做核对。复采时换成新目录，前两场选 seed 123。核对只读两个参考仓库，导出到新目录。

```bash
python3 tools/diagnostics/verify_ol1_routes.py \
  --audit ../rmua2026-platform/data/audits/ol1_seed123 \
  --splines ../RMUA2026-re/artifacts/tables/routes.csv \
  --out "runs/route_survey/review-$(date +%s)" \
  runs/route_survey/seed*-{c55NSf,dkbKy4,yKLv7a,eCtQ15,2dKGAu,44UwXd}
```

[采集器](../tools/diagnostics/ol1_routes.py)和[启动入口](../tools/collect_ol1_routes.sh)基于 Demo `b8b52b0` 工作区，未修改模拟器、碰撞、计时或计分。使用网络隔离、只读模拟器挂载、原版 GameConfig 和[项目传感器设置](../configs/simulator_settings.json)。NullRHI 关闭渲染，不采集相机或 HUD。未启用 PWM、VEL 或位置和阶段干预。主程序、Pak、配置和采集器 SHA-256 在核对 JSON 中。比对依据为 platform `dea2162` 的两份审计 JSON 和 RE `5f87053` 的静态样条表，输入哈希同见核对 JSON。

只读本次启动的子进程。按 GameConfig 的 RouteConfigs 逐路核对 RouteIndex 和 SegmentInterval，再从样条的组件数组取 actor，经根组件读取世界变换。直接读 actor 的同一变换偏移曾出现 NaN。工具要求版本哈希、地图日志、seed、初始状态和组件结构均匹配，两次间隔 0.5 秒的快照一致才输出。地址只供单个进程内去重。采集完成后主动对本次子进程发送 SIGKILL 并回收，退出码 -9 已记录。该方式没有验证 UE 正常关闭。

## 探索失败与检查

- [早期 ROS 启动失败](../runs/route_survey/ros4.log)时网络隔离导致主机名不可达，[路线表已出现但组件数为零](../runs/route_survey/check4.log)。在启动 roscore 前设置回环地址后进入 Pending1。
- 开启离屏渲染的 [123 首场](../runs/route_survey/seed123-20261229-142114-ixrpPH/simulator.log)、[123 复测](../runs/route_survey/seed123-20261229-142124-N5SsZA/simulator.log)及 [456](../runs/route_survey/seed456-20261229-142134-dPU1a5/simulator.log) 在 TERM 退出阶段触发 Vulkan 断言。三场关闭前读到的路线数据与最终表一致，未纳入六场核对。NullRHI 下 [TERM 仍异常退出](../runs/route_survey/seed123-20261229-142153-lHf8xg/collector.log)，[INT 在 5 秒内未退出](../runs/route_survey/seed123-20261229-142216-Y8oUP3/collector.log)。
- `python3 -m unittest tests.unit.test_ol1_routes -v` 通过 3 项，覆盖根节点读取、异常输入、姿态比较和保存表校验。启动脚本通过 `bash -n`。未跑全量单测或飞行闭环。
- 下一步用已有手飞记录离线对齐 road1 的 32→29、双目图像和得分变化，量化可见中心与组件根节点的偏差。后续队列需在自然阶段切换下独立验证。
