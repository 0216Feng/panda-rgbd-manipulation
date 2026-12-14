[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)
[![ROS2 Jazzy Software Checks](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml/badge.svg?branch=main)](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml)

# Panda RGB-D 机械臂抓取系统

Franka Panda 通过 RGB-D 自主定位工件，在 Gazebo 中完成避障抓放。Python 和 C++ 两条流程都能从实测关节状态出发，独立完成整轮任务。

**140/140 次抓放成功** · **20/20 次运动中停止通过** · **最大放置误差 3.22 mm**

[![Panda 抓起红色工件，经过中央高障碍并放稳，二倍速预览](docs/assets/demo/v1.1.0-showcase-preview.gif)](docs/assets/demo/v1.1.0-showcase.mp4?raw=1)

[观看 101 秒完整演示](docs/assets/demo/v1.1.0-showcase.mp4?raw=1) · ROS 2 Jazzy · MoveIt 2 · Gazebo Harmonic

## 从识别到放置

相机先用彩色图像找出工件，再用深度点云确定三维位置。机械臂接近目标、闭合双指、抬升工件，带载绕过障碍，下降放稳后松爪、撤离并回零。转运期间持续检查工件与周围物体的间隙。

```mermaid
flowchart LR
    A["RGB-D 相机"] --> B["无标记定位"]
    B --> C["目标位姿与碰撞场景"]
    C --> D["Python 任务编排"]
    C --> E["C++ / MTC 分阶段规划"]
    D --> F["ros2_control 臂与夹爪"]
    E --> F
    F --> G["Gazebo 仿真"]
    G --> H["独立位姿与关节反馈"]
```

- **Python** 根据几何条件筛选抓取候选并评分，结合 OMPL 全局规划和笛卡尔直线运动完成精细接近与放置。
- **C++ / MoveIt Task Constructor** 按抓取、转运、释放和回零组织任务阶段，生成候选分支并检查带载轨迹能否在时限内执行。

## 各场景表现

两个后端共用 80 份 RGB-D 输入。下表列出两端各自的完成次数，以及每种布局中两端记录到的最大放置误差。

| 场景 | Python | C++ / MTC | 最大放置误差 |
| --- | ---: | ---: | ---: |
| 固定位置 | 10/10 | 10/10 | 0.031 mm |
| 随机位置 | 30/30 | 30/30 | 2.135 mm |
| 中央高障碍 | 10/10 | 10/10 | 1.002 mm |
| 正 Y 侧障碍 | 10/10 | 10/10 | 3.218 mm |
| 负 Y 侧障碍 | 10/10 | 10/10 | 3.034 mm |
| 运动中取消与停稳 | 10/10 | 10/10 | — |

140 次抓放的最小抬升为 **120.45 mm**，全部完成实测回零。Gazebo 位姿用于带载状态判断和独立评分。运动中取消后，通过关节反馈确认机械臂停稳。

## 规划算法

在 OMPL 中加入考虑雅可比矩阵条件数和关节限位余量的路径代价，同时记录路径长度、平滑度、最小净空和关节跳变。90 次规划实验覆盖 5 种任务与 3 个随机种子。

| 规划器 | 上游原版 | 包装器对照 | 自定义代价 |
| --- | ---: | ---: | ---: |
| PRM | 15/15 | 15/15 | 15/15 |
| RRT* | 9/15 | 9/15 | 2/15 |

PRM 三种配置全部有解。在本组实验中，RRT* 采用自定义代价时求解成功的任务较少。

[快速上手](docs/reproduction.zh-CN.md) · [完整结果](artifacts/baselines/v1.1.0/README.zh-CN.md) · [规划数据](artifacts/baselines/v1.1.0/planning/README.zh-CN.md) · [v1.1.0 发版说明](docs/releases/v1.1.0.zh-CN.md)
