[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)
[![ROS2 Jazzy Software Checks](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml/badge.svg?branch=main)](https://github.com/0216Feng/panda-rgbd-manipulation/actions/workflows/ros2-ci.yml)

# Panda RGB-D Manipulation

Panda RGB-D runs vision-guided pick and place with a Franka Panda in Gazebo Harmonic. ROS 2 Jazzy connects RGB-D perception, MoveIt planning, ros2_control and independent checks of the simulated motion. Choose the Python pipeline or the C++ MoveIt Task Constructor (MTC) workflow.

## v1.1.0 | 15 December 2026

**Both workflows completed all 70 pick-and-place tasks and all 10 moving-stop checks per backend.** The release passed the seven simulation gates. These tests cover a simulated workcell only. Gazebo ground truth assists loaded-state handling and independent scoring. No hardware or industrial safety claim is made.

[Release notes](docs/releases/v1.1.0.md) · [Evidence](artifacts/baselines/v1.1.0/README.md) · [Reproduce](docs/reproduction.md) · [Acceptance record](docs/releases/v1.1.0-status.json)

[![Panda transferring the red block in front of a central barrier, 2× playback](docs/assets/demo/v1.1.0-showcase-preview.gif)](docs/assets/demo/v1.1.0-showcase.mp4?raw=1)

[Full 101-second recording](docs/assets/demo/v1.1.0-showcase.mp4?raw=1) · [Frame review](artifacts/baselines/v1.1.0/video.json)

| Registered task | Python | C++/MTC |
| --- | ---: | ---: |
| Fixed | 10/10 | 10/10 |
| Seeded random | 30/30 | 30/30 |
| Three obstacle layouts | 30/30 | 30/30 |
| In-motion cancellation and standstill | 10/10 | 10/10 |

The two workflows shared 80 fresh inputs. Maximum placement error was 3.22 mm across the 140 picks. Every interrupted pick kept its failed task outcome. Its stop was scored separately. [Comparison and limitations](artifacts/baselines/v1.1.0/comparison.md)

**Planning study.** The custom objective missed the performance target. Of 90 plan-only trials, 65 produced successful plans. The custom cost succeeded in 17/30 versus 24/30 for each reference. [Results including all failures](artifacts/baselines/v1.1.0/planning/README.md)

## Getting started

The public evidence can be checked with Python 3.10+ without starting ROS. For a build, use Ubuntu 24.04 and the pinned Gazebo Sim 8.11.0 SDK described in the reproduction guide.

```bash
python3 scripts/verify_release_records.py
python3 scripts/verify_v110.py
```

[Architecture](docs/architecture.md) · [Running the demo](docs/demo_script.md) · [Documentation](docs/README.md)

## Earlier experiments and releases

These earlier experiments and failures carry no v1.1.0 credit.

[v1.1.0-rc.19](docs/releases/v1.1.0-rc.19.md) · [2026-10-28](artifacts/baselines/recovered_cohort_20261028/overview.png) · [verify_recovered_evidence.py](scripts/verify_recovered_evidence.py)

<details><summary>Historical videos and planning studies</summary>

<a href="docs/assets/demo/gazebo_obstacle_pick.mp4?raw=1"><img src="docs/assets/demo/gazebo_obstacle_pick_preview.gif" width="360" alt="gazebo_obstacle_pick"></a>

<a href="docs/assets/demo/gazebo_safe_stop.mp4?raw=1"><img src="docs/assets/demo/gazebo_safe_stop_preview.gif" width="360" alt="gazebo_safe_stop"></a>

- [Grasp candidate planning](artifacts/baselines/m2_grasp_candidate_planning_20260922/README.md)
- [Planning families](artifacts/baselines/m2_planning_families_20260922/README.md)
- [Planning families 90](artifacts/baselines/m2_planning_families_90_20260922/README.md)
- [Obstacle full pipeline plan only](artifacts/baselines/m2_obstacle_full_pipeline_plan_only_20260923/README.md)
- [Obstacle full pipeline three scenario](artifacts/baselines/m2_obstacle_full_pipeline_three_scenario_20260923/README.md)
- [Mtc plan smoke](artifacts/baselines/m2_mtc_plan_smoke_20260923/README.md)
- [Mtc multistage plan smoke](artifacts/baselines/m2_mtc_multistage_plan_smoke_20260923/README.md)
- [Mtc collision scene smoke](artifacts/baselines/m2_mtc_collision_scene_smoke_20260927/README.md)
- [Mtc manipulation plan smoke](artifacts/baselines/m2_mtc_manipulation_plan_smoke_20260927/README.md)
- [Mtc gazebo geometry](artifacts/baselines/m2_mtc_gazebo_geometry_20260927/README.md)

</details>

[License](LICENSE) · [Third-party notices](THIRD_PARTY_NOTICES.md)
