[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)
[![ROS2 Jazzy Software Checks](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml/badge.svg?branch=main)](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml)

# Panda RGB-D 机械臂抓取系统

Franka Panda 在 Gazebo 中自主抓放工件。移动障碍进入预计路径时，系统取消当前轨迹，通过关节反馈确认停稳，再从实测姿态重新规划，完成抓取、放置与回零。

**[v1.3.0](docs/releases/v1.3.0.zh-CN.md) · 40/40 组规划成功** · **相对标准 RRTConnect，障碍路径代价降幅中位数 40.81%**

**v1.2.0 · 30/30 次动态避障抓放成功** · **平均落点误差 6.89 mm** · **横穿障碍接触 0 次**

[![Panda 遇到黄色障碍后停稳，重新规划并搬运红色工件](docs/assets/demo/v1.2.0-crossing-preview.gif)](docs/assets/demo/v1.2.0-crossing.mp4?raw=1)

[观看 79 秒完整动态恢复演示](docs/assets/demo/v1.2.0-crossing.mp4?raw=1) · ROS 2 Jazzy · MoveIt 2 · Gazebo Harmonic

## 从识别到放置

静态布局支持无标记 RGB-D 定位。动态横穿场景用 ArUco 定位工件，用深度点云跟踪障碍物。机械臂接近目标、闭合双指、抬升工件，带载绕过障碍，下降放稳后松爪、撤离并回零。转运期间持续检查工件与周围物体的间隙。

```mermaid
flowchart LR
    A["RGB-D 相机"] --> B["无标记定位"]
    B --> C["目标位姿与碰撞场景"]
    A --> I["ArUco 定位与障碍预测"] --> C
    C --> D["Python 任务编排"]
    C --> E["C++ / MTC 分阶段规划"]
    D --> F["ros2_control 臂与夹爪"]
    E --> F
    F --> G["Gazebo 仿真"]
    G --> H["独立位姿与关节反馈"]
    H --> D
```

- **Python** 根据几何条件筛选抓取候选并评分，结合 OMPL 全局规划和笛卡尔直线运动完成精细接近与放置。
- **C++ / MoveIt Task Constructor** 按抓取、转运、释放和回零组织任务阶段，生成候选分支并检查带载轨迹能否在时限内执行。

## 移动障碍横穿

跟踪器用深度点云估计障碍物的运动方向和速度，预测未来 0.65 秒内它可能占据的空间。MoveIt 检查剩余轨迹，Python 流程在停稳后调用 RRTConnect 重新规划。三种场景的平均抬升高度为 **129.54 mm**。

| 场景 | 完成抓放并回零 | 平均落点误差 |
| --- | ---: | ---: |
| 快速横穿 | 10/10 | 5.66 mm |
| 延迟横穿 | 10/10 | 7.12 mm |
| 慢速横穿 | 10/10 | 7.90 mm |

## 静态布局与运动中停止

[![Panda 抓起红色工件，经过中央高障碍并放稳，二倍速预览](docs/assets/demo/v1.1.0-showcase-preview.gif)](docs/assets/demo/v1.1.0-showcase.mp4?raw=1)

[观看 101 秒静态避障演示](docs/assets/demo/v1.1.0-showcase.mp4?raw=1)

v1.1 的两条流程共用 80 份 RGB-D 输入，完成 **140/140 次抓放**和 **20/20 次运动中停止**。静态布局最大放置误差为 **3.22 mm**。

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

每阶段设置 3 秒求解预算，先找精确可行解，再用剩余时间缩短绕行并优化关节姿态。固定尺寸的 C++ 雅可比矩阵计算将单次代价计算均时降低 **72.56%**。

分阶段策略在 **40/40 组**关节空间任务中求解成功，原生 RRT* 为 20/40。与标准 RRTConnect 相比，24 对障碍路径的积分代价降幅中位数为 **40.81%**，分阶段路径最小采样净空为 **7.095 mm**。

![求解率和无障碍、障碍路径的配对代价降幅](docs/releases/v1.3-dual/results.zh-CN.svg)

[查看分段对照演示](docs/releases/v1.3-dual/explore.html?raw=1) · [四种方法的结果](docs/releases/v1.3-dual/README.zh-CN.md) · [优化型规划器与预算曲线](docs/releases/v1.3-optimizers/README.zh-CN.md) · [早期 PRM 与 RRT* 对照](artifacts/baselines/v1.1.0/planning/README.zh-CN.md)

[快速上手](docs/reproduction.zh-CN.md) · [横穿结果与图表](docs/releases/v1.2-crossings/README.zh-CN.md) · [双后端数据](artifacts/baselines/v1.1.0/README.zh-CN.md) · [v1.3.0 发版说明](docs/releases/v1.3.0.zh-CN.md)
