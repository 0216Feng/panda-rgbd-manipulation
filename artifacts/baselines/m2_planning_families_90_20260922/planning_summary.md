# Planning-Only Grasp Candidate Benchmark

- Trials: 90
- Successful prevalidations: 37
- Bounded recovery required: 46
- Hard failures: 7
- Success rate: 41.1% (95% Wilson CI 31.5%-51.4%)
- Strict-feasible candidate sets: 37
- Physical execution verified: no

This benchmark starts a fresh Gazebo/MoveIt PlanningScene for every trial, evaluates collision-checked MoveIt global and Cartesian candidate paths, and stops before commanding the arm or gripper. It measures planning quality and does not contribute to physical grasp reliability.

## By Planner

| Pipeline / planner | Strict | Recovery required | Hard failure | Planning time (s) | Path (rad) | Max step (rad) | Tortuosity | Min obstacle clearance (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| ompl / RRTConnectkConfigDefault | 16/30 (53.3%, CI 36.1%-69.8%) | 12/30 | 2/30 | 0.0393 | 2.7731 | 0.0239 | 1.0455 | 0.0130 |
| pilz_industrial_motion_planner / PTP | 10/30 (33.3%, CI 19.2%-51.2%) | 20/30 | 0/30 | 0.0004 | 2.1172 | 0.0218 | 1.0000 | 0.0141 |
| stomp / STOMP | 11/30 (36.7%, CI 21.9%-54.5%) | 14/30 | 5/30 | 0.0278 | 1.8642 | 0.0240 | 1.0009 | 0.0122 |

## By Scenario Family

| Scenario family | Pipeline / planner | Strict | Recovery required | Hard failure |
| --- | --- | ---: | ---: | ---: |
| center_tall_barrier | ompl / RRTConnectkConfigDefault | 6/10 (60.0%, CI 31.3%-83.2%) | 2/10 | 2/10 |
| center_tall_barrier | pilz_industrial_motion_planner / PTP | 0/10 (0.0%, CI 0.0%-27.8%) | 10/10 | 0/10 |
| center_tall_barrier | stomp / STOMP | 1/10 (10.0%, CI 1.8%-40.4%) | 5/10 | 4/10 |
| negative_y_barrier | ompl / RRTConnectkConfigDefault | 10/10 (100.0%, CI 72.2%-100.0%) | 0/10 | 0/10 |
| negative_y_barrier | pilz_industrial_motion_planner / PTP | 10/10 (100.0%, CI 72.2%-100.0%) | 0/10 | 0/10 |
| negative_y_barrier | stomp / STOMP | 10/10 (100.0%, CI 72.2%-100.0%) | 0/10 | 0/10 |
| positive_y_barrier | ompl / RRTConnectkConfigDefault | 0/10 (0.0%, CI 0.0%-27.8%) | 10/10 | 0/10 |
| positive_y_barrier | pilz_industrial_motion_planner / PTP | 0/10 (0.0%, CI 0.0%-27.8%) | 10/10 | 0/10 |
| positive_y_barrier | stomp / STOMP | 0/10 (0.0%, CI 0.0%-27.8%) | 9/10 | 1/10 |

## Failure Reasons

- grasp candidate prevalidation requires bounded recovery; no strict-feasible candidate was found: 46
- grasp_candidate_prevalidation: no eligible reachable candidate; yaw=0.0: planning failed: action_status=6, moveit_error_code=99999; yaw=90.0: planning failed: action_status=6, moveit_error_code=99999; yaw=-90.0: planning failed: action_status=6, moveit_error_code=99999; yaw=180.0: planning failed: action_status=6, moveit_error_code=99999: 5
- grasp_candidate_prevalidation: all planned candidates violate the minimum joint-limit margin after 2 round(s); yaw=180.0:0.0024: 1
- grasp_candidate_prevalidation: all planned candidates violate the minimum joint-limit margin after 2 round(s); yaw=0.0:0.0000, yaw=90.0:0.0000, yaw=180.0:0.0000: 1
