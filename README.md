[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)
[![ROS2 Jazzy Software Checks](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml/badge.svg?branch=main)](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml)

# Panda RGB-D Manipulation

A Franka Panda uses RGB-D to locate a workpiece, plan around obstacles, grasp and transport the load, place it upright and return home in Gazebo.

[![Panda picking and placing the red block in front of a barrier, 2× preview](docs/assets/demo/v1.1.0-showcase-preview.gif)](docs/assets/demo/v1.1.0-showcase.mp4?raw=1)

[Full demo · 101 s](docs/assets/demo/v1.1.0-showcase.mp4?raw=1) · [Quick start](docs/reproduction.md) · [Architecture](docs/architecture.md) · [v1.1.0 release notes](docs/releases/v1.1.0.md)

## Highlights

- **Paired workflows** — Python and C++/MoveIt Task Constructor share 80 RGB-D inputs.
- **140/140 successful picks** across fixed, randomized and three obstacle layouts, with a maximum placement error of 3.22 mm.
- **20/20 in-motion stops** verified by cancellation and measured standstill, with the interrupted pick outcomes preserved.

[Simulation results](artifacts/baselines/v1.1.0/README.md) · [Paired comparison](artifacts/baselines/v1.1.0/comparison.md) · [90-trial planning ablation](artifacts/baselines/v1.1.0/planning/README.md) · [Docs](docs/README.md)

ROS 2 Jazzy · MoveIt 2 · ros2_control · Gazebo Harmonic

Simulation only. Gazebo ground truth assists load handling and independent scoring. No real hardware was tested.
