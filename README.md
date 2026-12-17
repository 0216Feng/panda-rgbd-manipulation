[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)
[![ROS2 Jazzy Software Checks](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml/badge.svg?branch=main)](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml)

# Panda RGB-D Manipulation

Franka Panda picks and places a workpiece in Gazebo. When a moving obstacle intersects the predicted path, the arm cancels its trajectory, confirms standstill from joint feedback and replans from the measured pose to finish the task.

**[v1.3.0](docs/releases/v1.3.0.md) · 40/40 planning tasks solved** · **40.81% median barrier cost reduction vs stock RRTConnect**

**v1.2.0 · 30/30 crossings completed** · **6.89 mm mean placement error** · **Zero contacts with the crossing obstacle**

[![Panda stops for the yellow obstacle, replans and moves the red block](docs/assets/demo/v1.2.0-crossing-preview.gif)](docs/assets/demo/v1.2.0-crossing.mp4?raw=1)

[Watch the full 79-second recovery](docs/assets/demo/v1.2.0-crossing.mp4?raw=1) · ROS 2 Jazzy · MoveIt 2 · Gazebo Harmonic

## From perception to placement

Static layouts support markerless RGB-D localization. The crossing demo uses ArUco for the workpiece and depth points for the moving obstacle. The arm approaches, closes both fingers, lifts the load and moves past the barrier while checking clearance. It then lowers the block, releases it, retreats and returns home.

```mermaid
flowchart LR
    A["RGB-D camera"] --> B["Markerless localization"]
    B --> C["Target pose and collision scene"]
    A --> I["ArUco and obstacle prediction"] --> C
    C --> D["Python orchestration"]
    C --> E["C++ / MTC stages"]
    D --> F["ros2_control arm and gripper"]
    E --> F
    F --> G["Gazebo"]
    G --> H["Independent pose and joint feedback"]
    H --> D
```

- **Python** filters and scores candidate grasps, combining global OMPL planning with straight Cartesian motions for approach and placement.
- **C++ / MoveIt Task Constructor** organizes grasp, transfer, release and return into stages, generates candidate branches and checks loaded trajectories against the available execution time.

## Moving obstacles

A depth camera tracks the obstacle. MoveIt checks the remaining path against the space the obstacle is predicted to occupy over the next 0.65 seconds. The Python workflow uses RRTConnect to replan after the arm stops. Mean lift across all crossings was **129.54 mm**.

| Scene | Placed and returned home | Mean placement error |
| --- | ---: | ---: |
| Fast crossing | 10/10 | 5.66 mm |
| Delayed crossing | 10/10 | 7.12 mm |
| Slow crossing | 10/10 | 7.90 mm |

## Static layouts and in-motion stops

[![Panda lifts the red block, moves past the central barrier and places it upright, 2× preview](docs/assets/demo/v1.1.0-showcase-preview.gif)](docs/assets/demo/v1.1.0-showcase.mp4?raw=1)

[Watch the 101-second static obstacle demo](docs/assets/demo/v1.1.0-showcase.mp4?raw=1)

In v1.1 the two workflows shared 80 RGB-D inputs, completing **140/140 picks** and **20/20 in-motion stops**. Maximum placement error across the static layouts was **3.22 mm**.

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

With a 3-second solver budget per stage, the planner finds an exact feasible path first and spends the remaining time shortening detours and improving joint configurations. Fixed-size C++ Jacobian calculations cut mean cost evaluation time by **72.56%**.

Staged planning solved **40/40 joint-space tasks**, compared with 20/40 for upstream RRT*. Across 24 barrier pairs, median integral cost fell **40.81%** relative to stock RRTConnect. Minimum sampled clearance for staged paths was **7.095 mm**.

![Solve rate and matched cost reductions for barrier and free-space tasks](docs/releases/v1.3-dual/results.svg)

[Explore individual stages](docs/releases/v1.3-dual/explore.html?raw=1) · [Four-method results](docs/releases/v1.3-dual/README.md) · [Optimizing planners and budget curves](docs/releases/v1.3-optimizers/README.md) · [Earlier PRM and RRT* comparison](artifacts/baselines/v1.1.0/planning/README.md)

[Quick start](docs/reproduction.md) · [Crossing results and plots](docs/releases/v1.2-crossings/README.md) · [Two-backend results](artifacts/baselines/v1.1.0/README.md) · [v1.3.0 release notes](docs/releases/v1.3.0.md)
