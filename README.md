[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)
[![ROS2 Jazzy Software Checks](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml/badge.svg?branch=main)](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml)

# Panda RGB-D Manipulation

Franka Panda locates a workpiece with RGB-D and moves it past obstacles in Gazebo. The Python and C++ workflows each complete the task from measured joint states through release and return home.

**140/140 successful picks** · **20/20 in-motion stops** · **3.22 mm maximum placement error**

[![Panda lifts the red block, moves past the central barrier and places it upright, 2× preview](docs/assets/demo/v1.1.0-showcase-preview.gif)](docs/assets/demo/v1.1.0-showcase.mp4?raw=1)

[Watch the full 101-second demo](docs/assets/demo/v1.1.0-showcase.mp4?raw=1) · ROS 2 Jazzy · MoveIt 2 · Gazebo Harmonic

## From perception to placement

Color segmentation locates the workpiece in the image. Depth points refine its 3D position. The arm approaches, closes both fingers, lifts the load and moves past the barrier while checking clearance. It then lowers the block, releases it, retreats and returns home.

```mermaid
flowchart LR
    A["RGB-D camera"] --> B["Markerless localization"]
    B --> C["Target pose and collision scene"]
    C --> D["Python orchestration"]
    C --> E["C++ / MTC stages"]
    D --> F["ros2_control arm and gripper"]
    E --> F
    F --> G["Gazebo"]
    G --> H["Independent pose and joint feedback"]
```

- **Python** filters and scores candidate grasps, combining global OMPL planning with straight Cartesian motions for approach and placement.
- **C++ / MoveIt Task Constructor** organizes grasp, transfer, release and return into stages, generates candidate branches and checks loaded trajectories against the available execution time.

## Results by scene

Both workflows used the same 80 RGB-D inputs. Each row shows outcomes by backend and the largest placement error observed across both.

| Scene | Python | C++ / MTC | Max placement error |
| --- | ---: | ---: | ---: |
| Fixed position | 10/10 | 10/10 | 0.031 mm |
| Random position | 30/30 | 30/30 | 2.135 mm |
| Tall central barrier | 10/10 | 10/10 | 1.002 mm |
| Positive Y barrier | 10/10 | 10/10 | 3.218 mm |
| Negative Y barrier | 10/10 | 10/10 | 3.034 mm |
| Cancel and stop in motion | 10/10 | 10/10 | — |

Minimum lift across the 140 picks was **120.45 mm**. All 140 returned home with measured feedback. Gazebo poses support load tracking and independent scoring. Joint feedback confirms standstill after cancellation.

## Motion planning

A custom OMPL objective integrates Jacobian conditioning and joint-limit margins along the path. The study also records path length, smoothness, minimum clearance and joint steps. The 90 planning trials span five tasks and three seeds.

| Planner | Upstream | Wrapper control | Custom cost |
| --- | ---: | ---: | ---: |
| PRM | 15/15 | 15/15 | 15/15 |
| RRT* | 9/15 | 9/15 | 2/15 |

PRM solved every case in all three configurations. With the same planning budget, RRT* solved fewer cases with the custom cost.

[Quick start](docs/reproduction.md) · [Full results](artifacts/baselines/v1.1.0/README.md) · [Planning data](artifacts/baselines/v1.1.0/planning/README.md) · [v1.1.0 release notes](docs/releases/v1.1.0.md)
