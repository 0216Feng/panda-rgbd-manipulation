# Planning-Only Grasp Candidate Benchmark

- Trials: 1
- Successful prevalidations: 0
- Strict full-pipeline successes: 0
- Validated bounded recoveries: 0
- Downstream planning failures: 0
- Bounded recovery required: 0
- Hard failures: 1
- Strict prevalidation success rate: 0.0% (95% Wilson CI 0.0%-79.3%)
- Full planning success rate: 0.0%
- Strict-feasible candidate sets: 0
- Physical execution verified: no

This benchmark starts a fresh Gazebo/MoveIt PlanningScene for every trial and never commands the arm or gripper. Strict mode stops after candidate prevalidation; full-pipeline plan-only mode also validates bounded recovery, lift, place, retreat, and return-home planning. It measures planning quality and does not contribute to physical grasp reliability.

## By Planner

| Pipeline / planner | Strict gate | Strict complete | Recovery validated | Downstream failure | Recovery required | Hard failure | Planning time (s) | Path (rad) | Max step (rad) | Tortuosity | Min obstacle clearance (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| ompl / RRTConnectkConfigDefault | 0/1 (0.0%, CI 0.0%-79.3%) | 0/1 | 0/1 | 0/1 | 0/1 | 1/1 | N/A | N/A | N/A | N/A | N/A |

## By Scenario Family

| Scenario family | Pipeline / planner | Strict gate | Strict complete | Recovery validated | Downstream failure | Recovery required | Hard failure |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| positive_y_barrier | ompl / RRTConnectkConfigDefault | 0/1 (0.0%, CI 0.0%-79.3%) | 0/1 | 0/1 | 0/1 | 0/1 | 1/1 |

## Failure Reasons

- grasp_candidate_prevalidation: no eligible reachable candidate; yaw=90.0: planning failed: action_status=6, moveit_error_code=99999; yaw=90.0: planning failed: action_status=6, moveit_error_code=99999; yaw=90.0: planning failed: action_status=6, moveit_error_code=99999; yaw=0.0: complete lookahead requires a valid contact approach; yaw=0.0: complete lookahead requires a valid contact approach; yaw=0.0: complete lookahead requires a valid contact approach; yaw=-90.0: branch 2/2: reverse branch connection: status=6, code=99999; yaw=-90.0: complete lookahead requires a valid contact approach; yaw=-90.0: complete lookahead requires a valid contact approach; yaw=180.0: complete lookahead requires a valid contact approach; yaw=180.0: complete lookahead requires a valid contact approach; yaw=180.0: complete lookahead requires a valid contact approach: 1
