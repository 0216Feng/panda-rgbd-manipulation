[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 Obstacle Full-Pipeline Plan-Only Baseline

This immutable planning artifact tests the entire execution-disabled task chain
in a `center_tall_barrier` scene. Three fresh-world OMPL/RRTConnect trials
completed strict grasp-candidate selection, pre-grasp planning, Cartesian
alignment and approach, lift, obstacle-aware transfer, collision-checked place
descent, retreat, and return-home planning.

- Trials: 3
- Strict prevalidation successes: 3/3
- Strict full-pipeline successes: 3/3
- Downstream planning failures: 0/3
- Mean selected obstacle clearance: 1.6 mm
- Mean selected joint path length: 3.765 rad
- Physical execution verified: no
- Arm trajectory commands sent: no
- Gripper commands sent: no
- Source fingerprint: `4477231c8ee70683ea2dfe06a791d5141b9e4870153ddd9ff3aa3edd604e4e30`

The runner waits until both `table` and `obstacle_block` are present in the
MoveIt PlanningScene before planning. The planning-only challenge places the
object in the clear positive-Y goal region because the negative-Y corner is
occupied by a static auxiliary obstacle. Candidate search uses three bounded
OMPL/IK samples per grasp yaw and validates the exact pre-place-to-place path.

This is planning evidence, not a physical grasp reliability claim. The 3/3
sample has a wide Wilson interval and should be expanded across scenario
families. Machine-readable truth is in `results.jsonl`, `summary.json`,
`planning_trials.csv`, `experiment_config.json`, and `source_manifest.json`.
Raw ROS logs and generated world copies remain ignored local run data.
