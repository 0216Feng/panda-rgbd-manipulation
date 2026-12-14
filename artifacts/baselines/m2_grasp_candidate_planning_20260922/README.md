[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 Grasp Candidate Planning Evidence

This compact artifact was generated from commit `ee857da` with a fresh
Gazebo/MoveIt PlanningScene for every trial. It evaluates grasp candidates with
collision-checked OMPL and Cartesian paths, then stops before commanding the
arm or gripper.

## Result

- Matrix: 3 static-obstacle scenarios x 3 OMPL planners = 9 trials.
- Strict prevalidation: 6/9 (66.7%, 95% Wilson CI 35.4%-87.9%).
- Safe rejection: all three `positive_y_barrier` trials required bounded
  recovery and were reported as failures.
- Physical execution verified: no.
- Fixed-candidate ablation: the full score profile changed 1/6 rank-one
  selections and increased mean selected clearance from 5.3 mm to 7.4 mm.

![Planner comparison](planning_summary.svg)

![Grasp score ablation](grasp_ablation.svg)

Maximum joint step and tortuosity are planning continuity/smoothness proxies;
they are not controller tracking measurements. The three rejected trials stay
in the denominator so recovery-only candidates cannot inflate the result.

## Evidence Files

- [`planning_trials.csv`](planning_trials.csv): one row per trial, including
  scenario, planner, result, metrics, and failure reason.
- [`summary.json`](summary.json): aggregate metrics and confidence intervals.
- [`grasp_ablation.csv`](grasp_ablation.csv): fixed-candidate policy replay.
- [`source_manifest.json`](source_manifest.json): SHA-256 fingerprints of the
  benchmark runner, packages, launch files, configuration, and tests.
- [`experiment_config.json`](experiment_config.json): exact matrix arguments
  and the matching source-manifest hash.

Raw ROS/Gazebo logs and generated worlds remain local under `artifacts/runs/`.
This artifact measures planning quality only and is intentionally separate from
the physical reliability evidence in [`../v1.0.0/`](../v1.0.0/README.md).
