# 宿主开发工具

| 任务 | 入口 |
| --- | --- |
| 构建独立开发镜像 | [build_image.sh](build_image.sh) |
| 启动 GPU 开发容器或进入已有环境 | [start_gpu_env.sh](start_gpu_env.sh) · [enter_env.sh](enter_env.sh) |
| 生成 ROS 消息与服务 | [build_interfaces.sh](build_interfaces.sh) |
| 启停一个本地模拟器场景 | [run_sim.sh](run_sim.sh) · [stop_sim.sh](stop_sim.sh) |
| 独立手飞采集得分、轨迹和双目 | [gate_survey.sh](gate_survey.sh) · [操作说明](../docs/gate_survey.md) |
| 运行本地单测入口 | [run_portable_tests.py](run_portable_tests.py) |
| 宿主侧诊断 | [diagnostics/](diagnostics/README.md) |

容器的源码挂载为 `/workspace/main`。有界实验及场次产物由 [evaluation/seed_runner/](../evaluation/seed_runner/README.md) 管理。宿主环境依赖见 [部署说明](../deployment/README.md)。
