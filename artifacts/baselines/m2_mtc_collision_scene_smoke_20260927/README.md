[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# MTC Collision-Scene Planning Smoke

This source-bound increment adds two collision objects and an independent
trajectory audit to the native C++ MoveIt Task Constructor path. All five
retained runs succeeded; three exercised the same frozen barrier. These are
integration smokes, not a physical grasp benchmark or a reliability estimate.

## Results

| Run | Motion stages | Elapsed (s) | Waypoints | Audited states | Minimum world clearance (mm) | Joint L1 path (rad) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [Single goal](single_goal/result.json) | 1 | 0.342 | 8 | 39 | N/A | 1.085 |
| [No scene](no_scene/result.json) | 3 | 0.337 | 30 | 243 | N/A | 5.039 |
| [Barrier 1](barrier_01/result.json) | 3 | 0.416 | 41 | 311 | 2.290 | 7.104 |
| [Barrier 2](barrier_02/result.json) | 3 | 0.501 | 40 | 331 | 12.623 | 10.494 |
| [Barrier 3](barrier_03/result.json) | 3 | 0.436 | 46 | 396 | 12.628 | 12.036 |

`elapsed_s` includes model/task/scene construction and planning, but excludes
launch startup and the final independent audit. It is not pure OMPL solve time
or end-to-end task time. Paths vary with stochastic planning; no efficiency
superiority is inferred from this sample.

## Scene and Audit

- The support surface is a `1.2 x 1.2 x 0.04 m` box centered at
  `(0.4, 0, -0.04)` in the robot model frame.
- A `0.04 m` cube is placed at `(0.414064, -0.0185851, 0.667302)` by a
  deterministic search over link-7 collision-mesh samples. Required endpoints
  remain collision-free with 35.288 mm minimum robot-to-barrier clearance.
- The transfer target uses joint positions
  `[-0.75, -0.55, 0.25, -2.05, -0.10, 1.75, 0.50]`. Joint 1 changed from
  `-0.35` in the earlier multistage smoke to create a longer transfer. Do not
  compare its path length or timing directly with the older task.
- Auditing up to 101 states per direct joint interpolation finds collision flags
  `[false, true, false]`: the direct transfer is blocked, not its endpoints.
- OMPL uses `longest_valid_segment_fraction=0.001`; each MoveTo stage and the
  task have a 10-second planning bound. The runner has a separate wall timeout.
- The returned serial solution is checked independently: correct stage order,
  goal endpoints and continuity within 0.001 rad, joint limits, and full-robot
  self/world collisions. Every segment is resampled with maximum per-joint
  step of 0.01 rad. All barrier solutions have positive sampled world clearance.

Dense discrete checking is not continuous swept-volume certification. The
2.290 mm smallest observed gap is not a deployable hardware safety margin.
This synthetic scene is not yet aligned with the Gazebo pick-and-place world.
No Cartesian grasp stages, gripper motion, payload attachment, controller
execution, or physical outcome is validated by these results.

## Reproduction and Provenance

After building both ROS packages and sourcing the workspace:

```bash
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile multistage --scene-profile barrier --timeout-s 60 \
  --output-dir artifacts/runs/mtc_collision_scene
```

Add `--rviz --hold-after-result-s 30` for MTC introspection. Use a new output
directory per run. Each retained directory includes the raw scrubbed log,
result, experiment configuration, and source manifest. Common runtime source
SHA256: `1d64b7cfe054d43c720232541abf0c844ea501d01d1b4b1d73479ec2202f8f1a`.
Versions: MoveIt core `2.12.4`, Panda configuration `3.1.0`, MTC core `0.1.8`.
All results explicitly set `execution_performed=false` and
`physical_execution_verified=false`.
