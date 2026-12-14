# Gazebo Physical Pick Benchmark

- Trials: 1
- Physical successes: 0
- Physical failures: 1
- Raw physical success rate: 0.0%
- Raw success rate 95% CI: [0.0%, 79.3%]
- Infrastructure startup failures: 0
- Valid-start task attempts: 1
- Valid-start physical successes: 0
- Valid-start physical success rate: 0.0%
- Valid-start success rate 95% CI: [0.0%, 79.3%]
- Mean lift delta: N/A m
- Lift delta stddev: N/A m
- Mean placement error: N/A m
- Placement error stddev: N/A m
- Mean final tilt: N/A deg
- Final tilt stddev: N/A deg
- Raw mean trial time: 120.38 s
- Valid-start mean trial time: 120.38 s

A trial passes only when the pipeline succeeds and Gazebo measurements verify lift height, final placement error, and upright orientation.

Raw success includes infrastructure startup failures. Valid-start success excludes only trials where controller spawners failed before the task began.

## Failure Categories

- timeout: 1

## Failure Reasons

- trial timed out after 120s; last pipeline state: gripper action /panda_hand_controller/follow_joint_trajectory is not available: 1

## Planner Comparison

| Planner | Raw success | Valid-start success | Infra failures | OMPL time (mean +/- std) | Joint path (mean +/- std) | C++ telemetry | C++ smoothness / max step | C++ mean / worst limit margin | Valid-start trial time (mean +/- std) | Place error (mean +/- std) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| fallback_chain | 0/1 (0.0%) | 0/1 (0.0%, 95% CI [0.0%, 79.3%]) | 0 | N/A +/- N/A s | N/A +/- N/A rad | 0/0 | N/A / N/A rad | N/A / N/A | 120.38 +/- 0.00 s | N/A +/- N/A m |

## Scenario Breakdown

| Input | Planner | Scenario | Raw success | Valid-start success |
| --- | --- | --- | ---: | ---: |
| rgbd | fallback_chain | baseline_001 | 0/1 (0.0%) | 0/1 (0.0%) |
