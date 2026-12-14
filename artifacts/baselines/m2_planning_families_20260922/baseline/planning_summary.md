# Planning-Only Grasp Candidate Benchmark

- Trials: 3
- Successful prevalidations: 3
- Success rate: 100.0% (95% Wilson CI 43.9%-100.0%)
- Strict-feasible candidate sets: 3
- Physical execution verified: no

This benchmark starts a fresh Gazebo/MoveIt PlanningScene for every trial, evaluates collision-checked MoveIt global and Cartesian candidate paths, and stops before commanding the arm or gripper. It measures planning quality and does not contribute to physical grasp reliability.

## By Planner

| Pipeline / planner | Success | Planning time (s) | Path (rad) | Max step (rad) | Tortuosity | Min obstacle clearance (m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| ompl / RRTConnectkConfigDefault | 1/1 (100.0%, CI 20.7%-100.0%) | 0.0139 | 1.6323 | 0.0228 | 1.0000 | 0.1074 |
| pilz_industrial_motion_planner / PTP | 1/1 (100.0%, CI 20.7%-100.0%) | 0.0006 | 1.4803 | 0.0218 | 1.0000 | 0.1206 |
| stomp / STOMP | 1/1 (100.0%, CI 20.7%-100.0%) | 0.0266 | 1.6514 | 0.0220 | 1.0000 | 0.1417 |
