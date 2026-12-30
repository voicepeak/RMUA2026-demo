# 第一阶段 PWM 与前置双目预瞄 · 2026-12-31

[逐场运行、输入哈希和故障](evidence/pwm_preview_20261231/runs.json) · [原固定偏航复算](evidence/pwm_preview_20261231/baseline.json) · [双目预瞄复算](evidence/pwm_preview_20261231/matched.json) · [前轮第一阶段](pwm_stage1.md)

仅在本地 RMUA 12.0.0.5 的 R1 → R3 用四路 PWM 测试。沿用预录的 63 个主路节点与开口引导点。双目参与配对、时效检查与离线评估。当前仍由预录路线生成参考，IMU、GPS、初始位姿提供状态估计，尚未用图像识别门或在线避障。没有使用调试真值，未修改模拟器、碰撞、计时和相机配置。分数取 HUD，切换由日志 ChangeState 1 → 2 复核，均为开发对照。

## 双目实际看到了什么

| seed 123 实拍 | 左目 | 右目 |
|---|---|---|
| R1 入弯 | [左图](evidence/pwm_preview_20261231/front_00556_left.jpg) | [右图](evidence/pwm_preview_20261231/front_00556_right.jpg) |
| 爬升时门框贴近画面上沿 | [左图](evidence/pwm_preview_20261231/front_00911_left.jpg) | [右图](evidence/pwm_preview_20261231/front_00911_right.jpg) |
| R3 转弯后 | [左图](evidence/pwm_preview_20261231/front_01542_left.jpg) | [右图](evidence/pwm_preview_20261231/front_01542_right.jpg) |

[预瞄算法](../planning/spacetime_local/preview_heading.py)沿原路径弧长向前取 14 m，连续展开方位角，离线平滑后将偏航角与偏航角速度送入 SE3。末端保持最后一段的前视方向。预瞄距离是本轮开发选择，约对应峰速下 1.1 s 的航程，不是已验证的避障制动距离。固定相机随机体俯仰，爬升和下降仍可能使门移出垂直视野。

[评估器](../tools/diagnostics/stage1_view.py)在距下一个路径节点 8–20 m 时，用估计位姿和[名义相机模型](experiments/perception/stereo_geometry_baseline.md)投影该节点。第一点离起飞位置不足 8 m，余下 62 个可评估。连续至少 0.5 s 同时投影在左右图内才计数。以控制日志采样比较两版，超过 100 ms 的空档不连接。另按控制日志观察到的双目配对时间插值估计位姿，超过 150 ms 的空档不连接。这个指标只衡量候选中心的几何覆盖，不包含遮挡、门框完整度和检测置信度。

| 种子 | 旧版 → 新版用时 s | 旧版 → 新版余量 s | 同口径投影覆盖 | 新版按配对时间投影 | 最近距离 ≤0.5 m 的节点 |
|---|---|---|---|---|---|
| 123 | 175.505 → 164.947 | 4.495 → 15.053 | 14 → 50 / 62 | 50 / 62 | 49 → 63 / 63 |
| 42 | 173.970 → 161.573 | 6.030 → 18.427 | 14 → 52 / 62 | 51 / 62 | 49 → 63 / 63 |

新版两个种子的水平视线误差 p95 均小于 2°。按配对时间复算，两场都未达到半秒的点集中在按飞行顺序编号的第 24–30、45–48 点。两场按约 1 Hz 抽存的 171、170 对 960×720 JPEG 均有 ORB 双向匹配及基础矩阵内点，每对正视差内点数中位数分别为 611、605.5。匹配统计覆盖整幅图像，未验证深度精度。

对未达到半秒的点，保留相同的配对采样、前向深度、距离区间和时间空档限制，只去掉垂直画幅限制后，全部点都能连续投影至少 1.155 s。123 还漏了第 23 点。当前主要缺口是上下出画。失败点的可用时长、仅水平视野时长和双目视野时长见 `pair_samples.missed_windows`。

## 五种子得分表

本轮 5 个种子有 2 个完成，11 场合计 2 场完成。成功行给阶段切换耗时，失败行给起飞控制开始至最后一次发布的 IMU 时长，含起飞段。分数取最后一张可用 HUD。失败场次的分数可能滞后于实际中止点。按[轻量验收](flight/competition_first_acceptance.md)每个失败种子最多重试两次。

| seed | 场次 | HUD 分数 / 状态 | 秒 | 结果或首个故障 |
|---|---|---|---:|---|
| 123 | [Y6pr](evidence/pwm_preview_20261231/pwm-stage-123-20261230-204735-Y6pr.png) | 64 / Pending2 | 164.947 | 完成 |
| 456 | [xyXQ](evidence/pwm_preview_20261231/pwm-stage-456-20261231-002020-xyXQ.png) | 23 / State1 | 54.90 | 双目落后 402 ms |
| 456 | [gErF](evidence/pwm_preview_20261231/pwm-stage-456-20261231-002146-gErF.png) | 33 / State1 | 95.45 | 双目落后 402 ms |
| 456 | [Iuuz](evidence/pwm_preview_20261231/pwm-stage-456-20261231-002355-Iuuz.png) | 22 / State1 | 53.16 | 双目落后 405 ms |
| 789 | [ppgV](evidence/pwm_preview_20261231/pwm-stage-789-20261231-002513-ppgV.png) | 23 / State1 | 55.62 | 双目落后 402 ms |
| 789 | [TXdp](evidence/pwm_preview_20261231/pwm-stage-789-20261231-002646-TXdp.png) | 27 / State1 | 66.82 | 双目落后 408 ms |
| 789 | q2hg | 未知 / ChangeState 0 | 0.10 | 状态间隔 69 ms |
| 42 | [SwwY](evidence/pwm_preview_20261231/pwm-stage-42-20261230-205053-SwwY.png) | 64 / Pending2 | 161.573 | 完成 |
| 2026 | [mepV](evidence/pwm_preview_20261231/pwm-stage-2026-20261231-002910-mepV.png) | 0 / Pending1 | 0.12 | 状态间隔 75 ms |
| 2026 | [heVk](evidence/pwm_preview_20261231/pwm-stage-2026-20261231-002948-heVk.png) | 0 / Pending1 | 0.10 | 状态间隔 72 ms |
| 2026 | [WuqD](evidence/pwm_preview_20261231/pwm-stage-2026-20261231-003011-WuqD.png) | 26 / State1 | 61.97 | 双目落后 408 ms |

123、42 的估计峰速分别为 12.415、12.401 m/s，跟踪误差均方根 0.253、0.299 m，最大 0.836、0.986 m。按轨迹最近距离统计，最差节点分别为 0.454、0.406 m。双目相对 IMU 的时间差 p95 分别为 315、318 ms。六次双目过期时，距最后一对图像中较早的回调仅过了 122–164 ms 墙钟，触发项均为图像源时间相对 IMU 超限。无法凭这两个不同的时钟直接分解渲染、传输和调度延迟。

## 稳定性和复现

Demo `fa00128` 加工作区改动。保持路径节点，阻力补偿改为按机体系速度分轴计算并转回 NED，跟踪控制器原有水平 1.5 m/s² 和竖直 2 m/s² 限幅不变。规划加速度预算 1.445 m/s²，阻力参数 0.0089 m⁻¹，竖直参考速度参数 3.065 m/s，参考时长 160.579 s。飞行指令由 IMU 时钟驱动。角速度 1 rad/s、倾角 0.25 rad、跟踪误差 1.8 m、状态间隔 50 ms、双目配对 5 ms 与新鲜度 400 ms 等保护不变。未单独隔离航向、阻力与速度规划各自的贡献。

沿用[本地运行环境](ol1_stage.md#重跑)。每条启动命令只运行一场。启动脚本默认不绑定 CPU。仅在已核实本机拓扑时，可在命令前加 `RMUA_SIM_CPUS=0-11`。每个场次保存在 `runs/ol1_stage/<scene>/`，含控制脚本、轨迹、配对索引、抽样左右图和失败现场。旧场次复算省略 `--images`。

```bash
bash tools/diagnostics/ol1_stage.sh /path/to/simulator_12.0.0.5 pwm-stage 123
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -m tools.diagnostics.stage1_view --images runs/ol1_stage/pwm-stage-123-20261230-204735-Y6pr
```

各场参考表、预瞄、计时、SE3 和相机配置的哈希相同，启动条件有变化，不能把差异归因于 seed。前九场控制入口哈希前缀为 `349db49c`。heVk、WuqD 使用当前 `0ebc5a30`，在等满 20 对图像基础上增加至少 3 s 启动预热，并提前导入飞行限幅模块。仍出现启动间隔超限，当前预热版本未复现全段完成。TXdp、q2hg、WuqD 将模拟器绑定 CPU 0–11。q2hg 尝试以 800×450 启动桌面窗口，模拟器恢复到 1280×720，该场未获得 HUD，已撤回窗口尺寸选项。

gErF 的旧截屏受其他窗口遮挡，旧目录 `hud/` 仅在本地保留，不应上传。该场表中图片取自独立窗口采集的 `own/`。从 Iuuz 开始，PWM 赛段入口使用 [XComposite 窗口采集](../evaluation/metrics/stage_hud.py)，仅匹配唯一的 RMUA 窗口。部分宿主启动进程退出码为 143，最终结果由容器写出的摘要、阶段日志与可用 HUD 交叉核对。

## 版本与提交前复核

| 控制入口版本 | Git 提交 | `stage1_pwm.py` SHA-256 前缀 | 对应场次 |
|---|---|---|---|
| 固定偏航 | [5627f6b](https://github.com/voicepeak/RMUA2026-demo/commit/5627f6bc2dc57545fead7a159194b45317df3293) | `b90fd780` | CQgi、8xUn |
| 双目预瞄 | [9c78b8b](https://github.com/voicepeak/RMUA2026-demo/commit/9c78b8b8bc987094582da481f7597a5ded18a917) | `349db49c` | Y6pr、SwwY 等前九场 |
| 双目预瞄加预热 | [c4ab0d1](https://github.com/voicepeak/RMUA2026-demo/commit/c4ab0d128c24676fe02837a5a6d35cb6a4c1a61b) | `0ebc5a30` | heVk、WuqD |

上表按场次保存的控制入口源码核对。运行时工作区还包含独立手飞采集改动，提交时仅保留 PWM 相关内容。HUD 采集及启动条件以各场记录为准。固定偏航和预瞄两个提交分别生成的参考表与 CQgi、Y6pr 的 `stage.npy` 逐字节一致。预热版的参考表与预瞄版相同。使用干净代码快照重算两版视野和 341 对抽样图像，输出与 `baseline.json`、`matched.json` 逐字节一致。

工作区相关单测与集成测试共 80 项通过，其中 4 项为独立手飞采集测试。干净代码快照通过 76 项，启动脚本语法与差异空白检查通过，未跑全量测试，提交时未复飞。

后续先在不发 PWM 时记录左右图和 IMU 各自的源时间、到达时间和配对完成时间，检查启动及持续传输抖动。保持原保护阈值。另在自建仿真中将固定相机垂直视野加入爬升与下降段的轨迹评估，复核节点过点距离、切段余量和双目连续覆盖后再安排下一轮。
