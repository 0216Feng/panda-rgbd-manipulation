# Planning-Only Grasp Candidate Benchmark

- Trials: 3
- Successful prevalidations: 1
- Success rate: 33.3% (95% Wilson CI 6.1%-79.2%)
- Strict-feasible candidate sets: 1
- Physical execution verified: no

This benchmark starts a fresh Gazebo/MoveIt PlanningScene for every trial, evaluates collision-checked MoveIt global and Cartesian candidate paths, and stops before commanding the arm or gripper. It measures planning quality and does not contribute to physical grasp reliability.

## By Planner

| Pipeline / planner | Success | Planning time (s) | Path (rad) | Max step (rad) | Tortuosity | Min obstacle clearance (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| ompl / RRTConnectkConfigDefault | 1/1 (100.0%, CI 20.7%-100.0%) | 0.0293 | 3.1343 | 0.0218 | 1.0356 | 0.0037 |
| pilz_industrial_motion_planner / PTP | 0/1 (0.0%, CI 0.0%-79.3%) | N/A | N/A | N/A | N/A | N/A |
| stomp / STOMP | 0/1 (0.0%, CI 0.0%-79.3%) | N/A | N/A | N/A | N/A | N/A |

## Failure Reasons

- grasp candidate prevalidation requires bounded recovery; no strict-feasible candidate was found: 1
- grasp_candidate_prevalidation: no eligible reachable candidate; yaw=0.0: planning failed: action_status=6, moveit_error_code=99999; yaw=90.0: planning failed: action_status=6, moveit_error_code=99999; yaw=-90.0: planning failed: action_status=6, moveit_error_code=99999; yaw=180.0: planning failed: action_status=6, moveit_error_code=99999: 1
