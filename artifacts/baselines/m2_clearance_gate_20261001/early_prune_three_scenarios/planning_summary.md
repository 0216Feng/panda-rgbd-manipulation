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
| ompl / RRTConnectkConfigDefault | 2/3 (66.7%, CI 20.8%-93.9%) | 2/3 | 0/3 | 0/3 | 0/3 | 1/3 | 0.0158 | 1.5524 | 0.0218 | 1.0000 | 0.0197 |

## By Scenario Family

| Scenario family | Pipeline / planner | Strict gate | Strict complete | Recovery validated | Downstream failure | Recovery required | Hard failure |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| center_tall_barrier | ompl / RRTConnectkConfigDefault | 0/1 (0.0%, CI 0.0%-79.3%) | 0/1 | 0/1 | 0/1 | 0/1 | 1/1 |
| negative_y_barrier | ompl / RRTConnectkConfigDefault | 1/1 (100.0%, CI 20.7%-100.0%) | 1/1 | 0/1 | 0/1 | 0/1 | 0/1 |
| positive_y_barrier | ompl / RRTConnectkConfigDefault | 1/1 (100.0%, CI 20.7%-100.0%) | 1/1 | 0/1 | 0/1 | 0/1 | 0/1 |

## Failure Reasons

- grasp_candidate_prevalidation: no eligible reachable candidate; yaw=0.0: Cartesian fraction=0.853, required=0.980, joint_limit_margin=0.6621, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0006, required_obstacle_clearance_m=0.0050; yaw=0.0: Cartesian fraction=0.844, required=0.980, joint_limit_margin=0.6237, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0004, required_obstacle_clearance_m=0.0050; yaw=0.0: Cartesian fraction=0.853, required=0.980, joint_limit_margin=0.6735, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0011, required_obstacle_clearance_m=0.0050; yaw=90.0: Cartesian fraction=1.000, required=0.980, joint_limit_margin=0.0000, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0002, required_obstacle_clearance_m=0.0050; yaw=90.0: Cartesian fraction=1.000, required=0.980, joint_limit_margin=0.0000, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0018, required_obstacle_clearance_m=0.0050; yaw=90.0: Cartesian fraction=1.000, required=0.980, joint_limit_margin=0.0000, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0018, required_obstacle_clearance_m=0.0050; yaw=-90.0: Cartesian fraction=0.529, required=0.980, joint_limit_margin=0.4412, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0002, required_obstacle_clearance_m=0.0050; yaw=-90.0: Cartesian fraction=0.531, required=0.980, joint_limit_margin=0.4254, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0006, required_obstacle_clearance_m=0.0050; yaw=-90.0: Cartesian fraction=0.333, required=0.980, joint_limit_margin=0.1658, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0006, required_obstacle_clearance_m=0.0050; yaw=180.0: Cartesian fraction=0.000, required=0.980, joint_limit_margin=0.0000, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0008, required_obstacle_clearance_m=0.0050; yaw=180.0: Cartesian fraction=0.000, required=0.980, joint_limit_margin=0.0138, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0002, required_obstacle_clearance_m=0.0050; yaw=180.0: Cartesian fraction=0.100, required=0.980, joint_limit_margin=0.0342, required_joint_limit_margin=0.0100, moveit_error_code=1, minimum_obstacle_clearance_m=0.0020, required_obstacle_clearance_m=0.0050: 1
