# Planning-Only Grasp Candidate Benchmark

- Trials: 3
- Successful prevalidations: 2
- Strict full-pipeline successes: 2
- Validated bounded recoveries: 0
- Downstream planning failures: 0
- Bounded recovery required: 0
- Hard failures: 1
- Strict prevalidation success rate: 66.7% (95% Wilson CI 20.8%-93.9%)
- Full planning success rate: 66.7%
- Strict-feasible candidate sets: 2
- Physical execution verified: no

This benchmark starts a fresh Gazebo/MoveIt PlanningScene for every trial and never commands the arm or gripper. Strict mode stops after candidate prevalidation; full-pipeline plan-only mode also validates bounded recovery, lift, place, retreat, and return-home planning. It measures planning quality and does not contribute to physical grasp reliability.

## By Planner

| Pipeline / planner | Strict gate | Strict complete | Recovery validated | Downstream failure | Recovery required | Hard failure | Planning time (s) | Path (rad) | Max step (rad) | Tortuosity | Min obstacle clearance (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| ompl / RRTConnectkConfigDefault | 2/3 (66.7%, CI 20.8%-93.9%) | 2/3 | 0/3 | 0/3 | 0/3 | 1/3 | 0.0243 | 2.7251 | 0.0218 | 1.0931 | 0.0000 |

## By Scenario Family

| Scenario family | Pipeline / planner | Strict gate | Strict complete | Recovery validated | Downstream failure | Recovery required | Hard failure |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| center_tall_barrier | ompl / RRTConnectkConfigDefault | 1/1 (100.0%, CI 20.7%-100.0%) | 1/1 | 0/1 | 0/1 | 0/1 | 0/1 |
| negative_y_barrier | ompl / RRTConnectkConfigDefault | 1/1 (100.0%, CI 20.7%-100.0%) | 1/1 | 0/1 | 0/1 | 0/1 | 0/1 |
| positive_y_barrier | ompl / RRTConnectkConfigDefault | 0/1 (0.0%, CI 0.0%-79.3%) | 0/1 | 0/1 | 0/1 | 0/1 | 1/1 |

## Failure Reasons

- trial timed out after 180s; last task activity: Planning ompl_to_approach_recovery -> approach_recovery_pose with RRTConnectkConfigDefault.: 1
