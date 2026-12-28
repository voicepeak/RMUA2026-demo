# 手飞采集 · 得分瞬间的穿越点

**第一次只试前 2–3 次加分。** 让无人机尽量从门洞中央穿过，按 Esc 结束，再检查截图、前视图和坐标。这个工具只用于本地 RMUA 12.0.0.5 的独立 VEL 场次。它不改模拟器配置文件，不运行 PPO 或 PWM，不读取调试真值，分数只在事后分析。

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

脚本在 `.runtime_ws/gate_survey/` 构建消息，启动本地 roscore 和 1280×720 渲染窗口，使用 [项目传感器配置](../configs/simulator_settings.json)。采集结束后只向本脚本启动的两个进程组发送停止信号，再运行 OCR。无需另开 3300 节点。不要缩放、最小化或遮挡 RMUA 窗口右上角。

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
