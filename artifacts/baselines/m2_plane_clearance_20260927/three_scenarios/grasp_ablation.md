# Grasp Candidate Score Ablation

- Fixed candidate sets: 2
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 2

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 2 | 0.3079 | 0.3020 | 0.0075 | 2.5445 | 0.0239 | 1.0834 |
| joint_margin | 2 | 0.4034 | 0.2939 | 0.0068 | 2.6990 | 0.0218 | 1.1154 |
| full | 2 | 0.4158 | 0.2883 | 0.0127 | 3.2021 | 0.0239 | 1.1154 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | -90.0 | 98.094 | 0.0704 | 0.3135 | 0.0035 | panda_link6 / obstacle_block | 3.6281 | 0.0261 | 1.1668 |
| trial_001_round_01 | joint_margin | 0.0 | 99.336 | 0.2614 | 0.2971 | 0.0022 | panda_link6 / obstacle_block | 3.9372 | 0.0218 | 1.2308 |
| trial_001_round_01 | full | 0.0 | 102.418 | 0.2614 | 0.2971 | 0.0022 | panda_link6 / obstacle_block | 3.9372 | 0.0218 | 1.2308 |
| trial_002_round_01 | legacy | 0.0 | 99.269 | 0.5454 | 0.2906 | 0.0114 | panda_link6 / obstacle_block | 1.4608 | 0.0218 | 1.0000 |
| trial_002_round_01 | joint_margin | 0.0 | 101.996 | 0.5454 | 0.2906 | 0.0114 | panda_link6 / obstacle_block | 1.4608 | 0.0218 | 1.0000 |
| trial_002_round_01 | full | 90.0 | 105.479 | 0.5701 | 0.2795 | 0.0232 | panda_link6 / obstacle_block | 2.4671 | 0.0261 | 1.0000 |
