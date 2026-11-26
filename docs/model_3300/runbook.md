# model_3300 运行与产物

`model_3300` 用于独立 VEL 诊断场次。在线输入使用初始位姿、IMU、GPS、LiDAR、前双目和外部 NED 中心线。示例中心线来自 HITSZ 部署目录，基于录制的参考飞行航点。

## 本地 UE4

在仓库根目录运行。先准备好独立模拟器场景和 ROS Noetic 环境，并加载生成的 `airsim_ros` 消息。Python 环境需要 NumPy、OpenCV、PyYAML 和 ONNX Runtime。目录名里的 seed 便于核对场次，实际 seed 由模拟器启动参数决定。

```bash
run_dir="runs/model_3300/ue4/seed123-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p runs/model_3300/ue4
mkdir "$run_dir"
python3 -m rl_policy.runtime.official_joint_probe \
  --model rl_policy/policy/model_3300.onnx \
  --centerline /path/to/rmua_rl-native/deployments/path_point/1-3_center.yaml \
  --run-dir "$run_dir" --continuous
```

- 省略 `--continuous` 进入只读模式，只采样、推理和记录动作。连续模式可用 `--duration` 限定运行时长。
- `--zero-gates` 将门张量置零，用于和双目门输入做同配置对照。重复传入 `--centerline` 可按路线顺序加载多个分段，共享端点的切段容差为 3 m。
- `python3 -m rl_policy.evaluation.official_joint_probe` 仍接收同一套参数。已有的 `--run-dir` 路径仍可使用，每场需要各自的空证据目录。

## HITSZ 离线评测

使用外部 PPO 和 HITSZ 仓库的评测环境，通过 `--out` 指定新的结果目录。脚本默认加载仓库里的 `model_3300.pt` 和 PPO 仓库里的 `.hitsz-repro/v12.onnx`，也可显式指定 `--checkpoint` 与 `--v12`。 [评测入口](../../rl_policy/evaluation/evaluate_native_ppo.py)

```bash
mkdir -p runs/model_3300/hitsz
python3 -m rl_policy.evaluation.evaluate_native_ppo \
  --ppo-root /path/to/ruma2026-PPO \
  --hitsz-root /path/to/rmua_rl \
  --out "runs/model_3300/hitsz/val192-$(date -u +%Y%m%dT%H%M%SZ)"
```

## 产物位置

| 路径 | 内容 |
| --- | --- |
| `runs/model_3300/ue4/<场次>/joint_actions.jsonl` | 模型动作、输入门观测和路线进度 |
| `runs/model_3300/ue4/<场次>/joint_commands.jsonl` | 连续模式记录的已发布 VEL 指令 |
| `runs/model_3300/ue4/<场次>/joint_summary.json` | 场次模式、运行计数、故障和输入哈希 |
| `runs/model_3300/hitsz/<评测>/` | 外部 HITSZ 评测程序生成的产物 |
| [results.md](results.md) | 随 Git 保存的结果结论、证据引用和限制 |

`runs/` 被 Git 忽略。复盘时保留原始目录，记录代码提交、seed、模拟器版本、控制模式、标定、模型与中心线哈希、结果和首个失败原因。原始产物的实际位置由命令显式指定。

## 模型制品

| 制品 | SHA-256 |
| --- | --- |
| [model_3300.pt](../../rl_policy/policy/model_3300.pt) | `0eea6ee79885a15493d8e69398efe52d27e9da6d951901e51ba90f46624b4602` |
| [model_3300.onnx](../../rl_policy/policy/model_3300.onnx) | `568fbf5970a395c87d3b96c48545a9edfa06a6235aba96ff80d766c6aaad8f69` |

RTX 4090 检查点从 `joint-3060-u2501.pt` 续训，保存的更新步为 3301。配方指定 HITSZ revision `9ac9657334817ad0bac6db3520bca59e5f864bf3` 和 100 ms 控制周期。导出脚本需要 `--ppo-root`、`--hitsz-root`、`--checkpoint`、`--output`，并校验连续 12 步的动作和隐藏状态。 [导出入口](../../rl_policy/pipeline/export_joint_onnx.py)
