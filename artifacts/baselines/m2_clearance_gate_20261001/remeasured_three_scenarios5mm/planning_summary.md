# Planning-Only Grasp Candidate Benchmark

- Trials: 3
- Successful prevalidations: 3
- Strict full-pipeline successes: 3
- Validated bounded recoveries: 0
- Downstream planning failures: 0
- Bounded recovery required: 0
- Hard failures: 0
- Strict prevalidation success rate: 100.0% (95% Wilson CI 43.9%-100.0%)
- Full planning success rate: 100.0%
- Strict-feasible candidate sets: 3
- Physical execution verified: no

This benchmark starts a fresh Gazebo/MoveIt PlanningScene for every trial and never commands the arm or gripper. Strict mode stops after candidate prevalidation; full-pipeline plan-only mode also validates bounded recovery, lift, place, retreat, and return-home planning. It measures planning quality and does not contribute to physical grasp reliability.

## By Planner

| Pipeline / planner | Strict gate | Strict complete | Recovery validated | Downstream failure | Recovery required | Hard failure | Planning time (s) | Path (rad) | Max step (rad) | Tortuosity | Min obstacle clearance (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| ompl / RRTConnectkConfigDefault | 3/3 (100.0%, CI 43.9%-100.0%) | 3/3 | 0/3 | 0/3 | 0/3 | 0/3 | 0.0126 | 2.1155 | 0.0218 | 1.0000 | 0.0218 |

## By Scenario Family

| Scenario family | Pipeline / planner | Strict gate | Strict complete | Recovery validated | Downstream failure | Recovery required | Hard failure |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| center_tall_barrier | ompl / RRTConnectkConfigDefault | 1/1 (100.0%, CI 20.7%-100.0%) | 1/1 | 0/1 | 0/1 | 0/1 | 0/1 |
| negative_y_barrier | ompl / RRTConnectkConfigDefault | 1/1 (100.0%, CI 20.7%-100.0%) | 1/1 | 0/1 | 0/1 | 0/1 | 0/1 |
| positive_y_barrier | ompl / RRTConnectkConfigDefault | 1/1 (100.0%, CI 20.7%-100.0%) | 1/1 | 0/1 | 0/1 | 0/1 | 0/1 |
