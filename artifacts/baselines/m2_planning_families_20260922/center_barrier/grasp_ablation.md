# Grasp Candidate Score Ablation

- Fixed candidate sets: 1
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 0

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 1 | 0.1044 | 0.3128 | 0.0037 | 3.1343 | 0.0218 | 1.0356 |
| joint_margin | 1 | 0.1044 | 0.3128 | 0.0037 | 3.1343 | 0.0218 | 1.0356 |
| full | 1 | 0.1044 | 0.3128 | 0.0037 | 3.1343 | 0.0218 | 1.0356 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_02 | legacy | -90.0 | 98.340 | 0.1044 | 0.3128 | 0.0037 | panda_link6 / obstacle_block | 3.1343 | 0.0218 | 1.0356 |
| trial_001_round_02 | joint_margin | -90.0 | 98.862 | 0.1044 | 0.3128 | 0.0037 | panda_link6 / obstacle_block | 3.1343 | 0.0218 | 1.0356 |
| trial_001_round_02 | full | -90.0 | 102.178 | 0.1044 | 0.3128 | 0.0037 | panda_link6 / obstacle_block | 3.1343 | 0.0218 | 1.0356 |
