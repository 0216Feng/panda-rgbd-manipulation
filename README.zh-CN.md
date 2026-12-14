[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)
[![ROS2 Jazzy Software Checks](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml/badge.svg?branch=main)](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml)

# Panda RGB-D 机械臂抓取系统

本项目在 Gazebo Harmonic 中模拟 Franka Panda 的视觉抓放。ROS 2 Jazzy 连接 RGB-D 感知、MoveIt 规划、ros2_control 和独立运动验证。可选择 Python 流程或 C++ MoveIt Task Constructor（MTC）流程。

## v1.1.0 · 2026 年 12 月 15 日

**两端各完成 70 次抓放和 10 次运动中停止验证。** 七项仿真门槛全部通过。初始感知来自 RGB-D，带载处理和独立评分使用 Gazebo 真值。结论仅限仿真，不涵盖真实硬件或工业安全认证。

[发版说明](docs/releases/v1.1.0.zh-CN.md) · [验收证据](artifacts/baselines/v1.1.0/README.zh-CN.md) · [复现指南](docs/reproduction.zh-CN.md) · [七项门槛](docs/releases/v1.1.0-status.json)

[![Panda 在中央障碍前转运红色工件，二倍速预览](docs/assets/demo/v1.1.0-showcase-preview.gif)](docs/assets/demo/v1.1.0-showcase.mp4?raw=1)

[101 秒完整演示](docs/assets/demo/v1.1.0-showcase.mp4?raw=1) · [录像核验](artifacts/baselines/v1.1.0/video.json)

| 登记任务 | Python | C++/MTC |
| --- | ---: | ---: |
| 固定布局 | 10/10 | 10/10 |
| 固定种子随机布局 | 30/30 | 30/30 |
| 三类障碍布局 | 30/30 | 30/30 |
| 运动中取消与停稳 | 10/10 | 10/10 |

两个后端共享 80 份新输入。140 次抓放最大放置误差为 3.22 毫米。20 项停止验证保留了抓放中止的失败判定，停稳结果独立计分。[双端差异与限制](artifacts/baselines/v1.1.0/comparison.zh-CN.md)

**规划消融。** 90 项仅规划实验有 65 项成功。自定义代价通过 17/30，两组参考各通过 24/30，未达到预期收益。[查看全部结果及失败](artifacts/baselines/v1.1.0/planning/README.zh-CN.md)

## 快速开始

使用 Python 3.10 以上版本即可离线核对公开证据。构建使用 Ubuntu 24.04 和复现指南中指定的 Gazebo Sim 8.11.0 SDK。

```bash
python3 scripts/verify_release_records.py
python3 scripts/verify_v110.py
```

[系统架构](docs/architecture.zh-CN.md) · [运行演示](docs/demo_script.zh-CN.md) · [文档](docs/README.zh-CN.md)

## 历史实验与版本

下列资料保留早期方案及失败，不计入 v1.1.0 成绩。

[v1.1.0-rc.19](docs/releases/v1.1.0-rc.19.zh-CN.md) · [2026-10-28](artifacts/baselines/recovered_cohort_20261028/overview.png) · [verify_recovered_evidence.py](scripts/verify_recovered_evidence.py)

<details><summary>历史视频与规划实验</summary>

<a href="docs/assets/demo/gazebo_obstacle_pick.mp4?raw=1"><img src="docs/assets/demo/gazebo_obstacle_pick_preview.gif" width="360" alt="gazebo_obstacle_pick"></a>

<a href="docs/assets/demo/gazebo_safe_stop.mp4?raw=1"><img src="docs/assets/demo/gazebo_safe_stop_preview.gif" width="360" alt="gazebo_safe_stop"></a>

- [Grasp candidate planning](artifacts/baselines/m2_grasp_candidate_planning_20260922/README.zh-CN.md)
- [Planning families](artifacts/baselines/m2_planning_families_20260922/README.zh-CN.md)
- [Planning families 90](artifacts/baselines/m2_planning_families_90_20260922/README.zh-CN.md)
- [Obstacle full pipeline plan only](artifacts/baselines/m2_obstacle_full_pipeline_plan_only_20260923/README.zh-CN.md)
- [Obstacle full pipeline three scenario](artifacts/baselines/m2_obstacle_full_pipeline_three_scenario_20260923/README.zh-CN.md)
- [Mtc plan smoke](artifacts/baselines/m2_mtc_plan_smoke_20260923/README.zh-CN.md)
- [Mtc multistage plan smoke](artifacts/baselines/m2_mtc_multistage_plan_smoke_20260923/README.zh-CN.md)
- [Mtc collision scene smoke](artifacts/baselines/m2_mtc_collision_scene_smoke_20260927/README.zh-CN.md)
- [Mtc manipulation plan smoke](artifacts/baselines/m2_mtc_manipulation_plan_smoke_20260927/README.zh-CN.md)
- [Mtc gazebo geometry](artifacts/baselines/m2_mtc_gazebo_geometry_20260927/README.zh-CN.md)

</details>

[许可](LICENSE) · [第三方声明](THIRD_PARTY_NOTICES.zh-CN.md)
