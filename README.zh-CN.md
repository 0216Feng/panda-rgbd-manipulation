[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)
[![ROS2 Jazzy Software Checks](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml/badge.svg?branch=main)](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml)

# Panda RGB-D 机械臂抓取系统

Franka Panda 在 Gazebo 中通过 RGB-D 定位工件，规划避障路径，完成抓取、带载转运、放置和回零。

[![Panda 在中央障碍前抓放红色工件，二倍速预览](docs/assets/demo/v1.1.0-showcase-preview.gif)](docs/assets/demo/v1.1.0-showcase.mp4?raw=1)

[完整演示 · 101 秒](docs/assets/demo/v1.1.0-showcase.mp4?raw=1) · [快速上手](docs/reproduction.zh-CN.md) · [系统架构](docs/architecture.zh-CN.md) · [v1.1.0 发版说明](docs/releases/v1.1.0.zh-CN.md)

## 项目亮点

- **双后端同场景对照**　Python 与 C++/MoveIt Task Constructor 共用 80 份 RGB-D 输入。
- **140/140 次抓放成功**　覆盖固定、随机和三类障碍布局，最大放置误差 3.22 毫米。
- **20/20 次运动中停止通过**　分别核验取消和实际停稳，保留抓放中止结果。

[仿真成绩](artifacts/baselines/v1.1.0/README.zh-CN.md) · [双端对照](artifacts/baselines/v1.1.0/comparison.zh-CN.md) · [90 项规划消融](artifacts/baselines/v1.1.0/planning/README.zh-CN.md) · [文档](docs/README.zh-CN.md)

ROS 2 Jazzy · MoveIt 2 · ros2_control · Gazebo Harmonic

仅限仿真。带载处理与独立评分使用 Gazebo 真值，未验证真实硬件。
