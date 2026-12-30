# 手飞采集 · 得分瞬间的穿越点

**第一次只试前 2–3 次加分。** 让无人机尽量从门洞中央穿过，按 Esc 结束，再检查截图、前视图和坐标。这个工具只用于本地 RMUA 12.0.0.5 的独立 VEL 场次。它仅读取比赛允许的传感器，HUD 分数用于事后分析。

## Ubuntu / NVIDIA 快速启动

在有图形桌面的 Ubuntu 20.04、ROS Noetic 和可运行官方模拟器的机器上使用。用普通用户打开 X11 终端，关闭其他 ROS master、模拟器和控制节点。请使用系统 Python，退出 Conda。首次安装以下依赖。

```bash
sudo apt install python3-numpy python3-pil python3-tk x11-apps x11-utils tesseract-ocr tesseract-ocr-eng ros-noetic-message-generation
```

在 Demo 仓库根目录运行，替换为本机**包含 `Build/` 的模拟器目录**。若从 Windows 复制文件，请确认模拟器脚本和二进制文件有执行权限。使用已有 Linux 克隆时，先核对本地改动，再更新 main。

```bash
git pull --ff-only origin main
bash tools/gate_survey.sh /path/to/simulator_12.0.0.5 123
```

脚本在 `.runtime_ws/gate_survey/` 构建消息，启动本地 roscore 和 1280×720 渲染窗口，使用 [项目传感器配置](../configs/simulator_settings.json)。收到前视图像且能读取 HUD 截图后，才打开采集窗口。采集结束后只向本脚本启动的两个进程组发送停止信号，再运行 OCR。无需另开 3300 节点。不要缩放、最小化或遮挡 RMUA 窗口右上角。

## 怎么飞

1. 点击带前视图的 **Gate survey** 小窗，看到 `Press ENTER` 后按回车启用 VEL。第一次初始化最多等 25 秒。若没有画面，先检查 ROS 话题、显示和消息环境。
2. 按空格上升，观察画面和高度，松开后用 W 缓慢前进。对准门洞时按住 Shift 微调。每次过门不用手动打点。窗口中 HUD / Stereo 数字表示已存帧数。
3. 保持采集窗焦点，先直飞几扇门。松开方向键，按 Esc 结束。正常退出会尝试发送三次零速度指令，然后释放控制权。若控制失联或程序异常，直接停止本地模拟器，不能假定后端会自动悬停。

| 按键 | 功能 |
| --- | --- |
| W / S，A / D | 前后、左右平移 |
| 空格 / C，Q / E | 升降、左右转向 |
| Shift | 按住降到 0.25 m/s，默认上限 1 m/s，偏航 20°/s |
| X | 按住请求零速度，松开其他方向键后再松 X |
| Esc | 结束本轮采集 |

单场采集最多控制 200 秒。速度限制为首次小范围测量设置，整段时间限制仍生效。窗口失焦清除按键，输入心跳或相机过期会请求零速度。传感器健康、控制租约、ROS 图或指令时效检查失败会终止本轮。没有自动防撞、自动穿门或失联恢复。

## 高速仿真试飞

使用独立场次显式启用 `--high-speed`。采集窗口会显示当前的高速模式。传感器初始化通过后，窗口最多等待 120 秒让操作者按回车。

```bash
bash tools/gate_survey.sh /path/to/simulator_12.0.0.5 123 --high-speed
```

水平目标速度上限为 20 m/s，斜向输入也受同一水平上限约束。升降仍为 1 m/s，Shift 微调仍为 0.25 m/s，偏航仍为 20°/s。高速模式的 VEL 水平加速度设置为 2 m/s²。估计水平速度超过 22 m/s，或估计垂直速度绝对值超过 4 m/s 时退出。姿态、输入时效、失焦、租约和时长检查继续生效。飞行保护触发时，`session.json` 的 `flight_limit` 字段保存触发项和当时的倾角、线速度、角速度。

先在有充足制动距离的仿真直线段检查加速、松键减速和画面时效。用轨迹中的指令和估计速度区分 20 m/s 指令与实际达到的速度。默认场次维持 1 m/s 平移上限和 4 m/s 总速退出阈值。

本机的隔离容器快捷脚本默认启动高速练习场次。需要恢复飞行超限退出和官方撞击结束规则时，在命令末尾加 `--enforce-flight-limits`。

```bash
bash .runtime_ws/gate_survey/launch-high-speed.sh 123
```

窗口会显示 `Flight limits  /  recording only` 和 `Brake on release`。水平和升降目标各为 20 m/s，模拟器的水平加速度字段设为 8 m/s²。按下和松开会立即更新操作意图，飞行线程在下一次正常发布时发送。松开最后一个方向或偏航键、按住 X 或窗口失焦时，在指令时效和控制连接检查通过的条件下请求急停悬停。轨迹的 `vel_stop` 字段记录急停标志。Shift 仍用于 0.25 m/s 微调。

倾角、线速度和角速度超限的首次触发样本写入 `session.json` 的 `observed_flight_limits` 字段，手飞可继续。此选项只接受无外部网络接口的独立容器。

本机练习命令通过只读挂载临时 `GameConfig.json` 启用官方的 `IgnoreAllHitCollision` 调试项。物理碰撞、官方计时和出界结束判定继续生效。估计降级或 IMU 短时过期时，窗口和采集继续运行，VEL 暂停。状态和画面恢复后会显示 `Press ENTER to resume`，按回车重新接管。控制连接、传感器时效和 200 秒采集上限继续检查。

场次目录保存加载的 `game_config.json`。`session.json` 以 `collision_end_disabled: true` 标记练习，并在 `sensor_pauses` 记录控制暂停、最后的发布计数和重新接管时间。

## 窗口帧率与前视预览

2026-12-29 本机诊断。官方 12.0.0.5 进入赛道时记录 [`t.MaxFPS = "20"`](../runs/gate_survey/seed123-20261228-175925-7/simulator.log#L981)。同场 [手飞日志](../runs/gate_survey/seed123-20261228-175925-7/simulator.log#L997) 从 `ChangeState:1` 到 `ChangeState:12` 的帧号由 196 增至 511，19.638 秒内推进 315 帧，约 16.0 FPS。该场最终因 `STATE_DEGRADED` 退出，未确定与帧率的关系。

改动前，Gate survey 小窗取自[双目采集循环](../evaluation/gate_survey/capture.py)，每轮最短 100 ms，保存图片后才更新预览。[界面](../evaluation/gate_survey/__main__.py) 每 30 ms 检查一次，只有预览变化才换图。即使大窗达到 20 FPS，旧版小窗每秒也最多更新约 10 张新图。HUD 截图频率同样不能用于推算大窗帧率。

本机 i7-12700H、RTX 3060 Laptop 6 GiB、驱动 595.112.07，Demo `b8b52b0` 加工作区改动，Noetic 容器、Xorg、Vulkan、seed 123、1280×720 和[项目传感器配置](../configs/simulator_settings.json)。两场均停在起点，不开手飞界面，不发布控制指令。首轮第二场因 ROS 话题残留提前开始采样，[原始记录](../runs/gate_survey/fps-20261229/result.log)保留。下表仅用反序复测，收到第一张前左图像后等 1.5 秒再采样约 19 秒。

| 起点短测 | 引擎帧数 / 墙钟秒数 | 平均 FPS | 整卡平均利用率 | 最忙的模拟器线程占单个逻辑核 |
| --- | --- | --- | --- | --- |
| [开启 HUD 和双目采集](../runs/gate_survey/fps-20261229/repeat/capture/simulator.log) | 348 / 22.116 | 15.74 | 62.8% | 99.2% |
| [关闭采集](../runs/gate_survey/fps-20261229/repeat/idle/simulator.log) | 351 / 21.891 | 16.03 | 65.2% | 99.4% |

帧率按 `ChangeState:0` 至 `PreExit Game` 的帧号差计算，跨 999 回绕一次，含初始化和退出过渡。未测屏幕实际刷新或逐帧卡顿。[采集计数](../runs/gate_survey/fps-20261229/repeat/result.log)显示前左回调 307 次，约 15.9 Hz，保存 192 对双目。两场显存峰值均为 1903 MiB。每组仅一次，未定位最忙线程是否在等待，也未确定低于 20 FPS 的具体原因。[采样脚本](../runs/gate_survey/fps-20261229/repeat/sample.py) · [环境](../runs/gate_survey/fps-20261229/repeat/environment.txt) · [统计](../runs/gate_survey/fps-20261229/repeat/summary.txt)

### 预览独立刷新

现在沿用原启动命令即可。双目配对后立即生成左图预览，存图线程每轮取最新一对，最多留一对待写。HUD 和双目存图仍各以 10 Hz 为目标。预览和已保存图像都按一对中较早的回调时刻检查 400 ms 时效，飞行时还分别核对模拟时间，任一过期都请求零速度。

同机、同配置在起点打开真实 Tk 窗口，每场采样 17 秒，不启动飞行线程，不发控制指令。下表使用默认 CPU 调度。延迟从前左 ROS 回调算到 Tk 图片控件更新，未包含仿真渲染、传输至 ROS 和屏幕显示耗时。

| 版本 | 前左回调 | 小窗换图 | 延迟中位数 / P95 | 退出后双目文件对数 |
| --- | ---: | ---: | ---: | ---: |
| [原版](../runs/gate_survey/preview-20261229/baseline/result.log) | 259 | 169（9.94 FPS） | 111 / 151 ms | 169 对 |
| [独立预览](../runs/gate_survey/preview-20261229/after/result.log) | 257 | 256（15.06 FPS） | 48 / 72 ms | 170 对 |
| [独立预览复测](../runs/gate_survey/preview-20261229/confirm/result.log) | 260 | 259（15.24 FPS） | 50 / 69 ms | 169 对 |

退出时仍在写的一对可能晚于窗口关闭时的计数。六场[文件检查](../runs/gate_survey/preview-20261229/checked.log)均通过，包括解码、尺寸、时间戳顺序和配对容差。[采样代码](../runs/gate_survey/preview-20261229/bench.py) · [版本与环境](../runs/gate_survey/preview-20261229/environment.txt)

### 可选的模拟器 CPU 调度

本机 i7-12700H 的逻辑 CPU 0–11 对应六个性能核。仅将模拟器限制到这些核，ROS 和采集进程保持默认调度。新版两轮引擎帧率分别从 [14.96 提至 15.57 FPS](../runs/gate_survey/preview-20261229/after/summary.txt) 和从 [15.13 提至 15.85 FPS](../runs/gate_survey/preview-20261229/confirm/summary.txt)。短测未达到 20 FPS，未确认移动中收益。默认不设亲和性。仅在已核对 CPU 编号的本机上，可在原启动命令前加 `RMUA_SIM_CPUS=0-11`。例如本机隔离容器使用超限退出时可运行

```bash
RMUA_SIM_CPUS=0-11 bash .runtime_ws/gate_survey/launch-high-speed.sh 123 --enforce-flight-limits
```

通用入口 `tools/gate_survey.sh` 识别该环境变量。本机快捷脚本在 Git 外，其他容器启动器需另行传入同名变量。对照实验直接用 `taskset` 启动模拟器，[启动脚本参数测试](../runs/gate_survey/preview-20261229/affinity.log)用替身确认默认列表、指定列表和非法值退出。

## 看结果

终端打印新建的 `runs/gate_survey/seed123-日期-时间-进程号/`。原始文件留在本机。先看 `analysis.json` 的识别帧数、候选数和待核对数，再看 `score_events.csv`。

| 文件 | 用途 |
| --- | --- |
| `score_events.csv` | 分数变化、前后 HUD 路径、时间窗宽、估计穿越位置和最近双目图像。只给 `candidate` 行填写坐标 |
| `trajectory.jsonl` | 目标 40 Hz，每次发布对应的 IMU 回调单调时刻、模拟时间、IMU/GPS 估计位姿、速度、姿态和 VEL 指令 |
| `hud/`、`hud.jsonl` | 目标 10 Hz，右上角 PNG 和每次截取的起止时刻 |
| `stereo/`、`stereo.jsonl` | 目标 10 Hz，左右 JPEG 与各自的模拟器时间戳，配对容差 5 ms |
| `ocr.jsonl`、`session.json` | OCR 原文、可疑零值修正、声明的种子、版本、帧数和结束原因 |

坐标为 NED 米，依次是北、东、下。两侧各两帧稳定读数、相邻帧增加 1 分、时间连续且轨迹可插值时，取变化时间窗中点，按主机单调时钟对轨迹插值。再用估算出的模拟时间关联前后 200 ms 内最近的一对图像。时间窗覆盖的是截图采样不确定性，HUD 刷新与传感器传输延迟仍未知。

`jump_or_reset` 为跳分或回落，`hud_gap` 为漏读或采样间隔过大，`unstable` 为前后证据不足，`state_change` 为状态变更，`pose_gap` 为轨迹不连续或越界。保留这些行人工检查。不能用得分推断唯一门编号，也不能把穿越位置直接视为门框中心。请回看事件前几帧的双目画面。

### 离线重算

```bash
run=$(ls -dt runs/gate_survey/seed123-* | head -1)
python3 -m evaluation.gate_survey analyze "$run" --lag-ms 0
```

默认重用已有 OCR，重写派生 CSV 和分析摘要。用 `--reread` 重跑 OCR。只有测得相对延迟后才调 `--lag-ms`，正值表示向更早的轨迹时刻回查。对比不同延迟时另存派生结果。若识别率低，先检查 HUD 裁剪、窗口分辨率及原始 OCR。若没生成轨迹，检查 `session.json`、`simulator.log`、`ros.log`。

### 已有模拟器环境

若已自行启动同机 ROS master 和独立的 1280×720 X11 渲染场景，并已加载 Noetic 与 `airsim_ros/VelCmd` 消息，可跳过启动脚本。手动入口只记录所填种子，不会重启场景或修改实际种子。结束后需自行关闭该场模拟器。

```bash
python3 -m evaluation.gate_survey fly --seed 123
```

首轮对照建议保留整个场次目录。标明实际飞过的门数和异常时刻，先核对 [历史计分记录](https://github.com/voicepeak/rmua2026-platform/blob/dea2162bd9cb18a7c962828121f42eb1a707a548/foundation/reports/g2_score_route_20261109.md) 中出现过的重复触发问题，再决定如何汇总不同场次。
