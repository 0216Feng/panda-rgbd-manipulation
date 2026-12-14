# Planning-Only Grasp Candidate Benchmark

- Trials: 9
- Successful prevalidations: 6
- Success rate: 66.7% (95% Wilson CI 35.4%-87.9%)
- Strict-feasible candidate sets: 6
- Physical execution verified: no

This benchmark starts a fresh Gazebo/MoveIt PlanningScene for every trial, evaluates collision-checked OMPL and Cartesian candidate paths, and stops before commanding the arm or gripper. It measures planning quality and does not contribute to physical grasp reliability.

## By Planner

| Planner | Success | Planning time (s) | Path (rad) | Max step (rad) | Tortuosity | Min obstacle clearance (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| PRMkConfigDefault | 2/3 (66.7%, CI 20.8%-93.9%) | 0.0729 | 3.5928 | 0.0218 | 1.0384 | 0.0119 |
| RRTConnectkConfigDefault | 2/3 (66.7%, CI 20.8%-93.9%) | 0.0128 | 2.3834 | 0.0218 | 1.0207 | 0.0018 |
| RRTstarkConfigDefault | 2/3 (66.7%, CI 20.8%-93.9%) | 8.0024 | 2.5548 | 0.0238 | 1.0253 | 0.0084 |

## Failure Reasons

- grasp candidate prevalidation requires bounded recovery; no strict-feasible candidate was found: 3
