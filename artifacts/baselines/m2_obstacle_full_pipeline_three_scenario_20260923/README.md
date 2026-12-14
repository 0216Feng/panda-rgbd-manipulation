[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 Three-Scenario Obstacle Full-Pipeline Baseline

This immutable planning artifact expands full-pipeline plan-only validation to
three obstacle families. Every trial starts a fresh Gazebo/MoveIt world, waits
for required PlanningScene objects, and keeps arm and gripper execution
disabled.

- Trials: 3
- Strict prevalidation successes: 2/3
- Strict full-pipeline successes: 2/3
- Recovery downstream failures: 1/3
- Hard failures: 0/3
- Physical execution verified: no
- Source fingerprint: `35ae78288768d814039142ce2a5e33df5e135dc639237da210c01a34e0b80358`

| Scenario | Result | Interpretation |
| --- | --- | --- |
| `center_tall_barrier` | strict full chain passed | grasp, transfer, place, retreat, and return-home planned |
| `negative_y_barrier` | strict full chain passed | mirrored obstacle layout remained reachable |
| `positive_y_barrier` | recovery downstream failure | no strict approach; bounded OMPL recovery could not reach the contact branch |

The retained positive-Y failure is not an infrastructure error. Its 12 sampled
grasp branches reached at most `0.59375` of the collision-checked Cartesian
contact path. The selected bounded-recovery branch kept a healthy `0.406`
normalized joint-limit margin, but still failed closed at
`ompl_to_approach_recovery`. This exposes a directional reachability limitation
in the current single-side grasp geometry.

Machine-readable truth is in `results.jsonl`, `summary.json`,
`planning_trials.csv`, `experiment_config.json`, and `source_manifest.json`.
Raw ROS logs and generated world copies remain ignored local run data.
