# Grasp Candidate Score Ablation

- Fixed candidate sets: 6
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 1

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 6 | 0.2988 | 0.2933 | 0.0053 | 2.7612 | 0.0218 | 1.0281 |
| joint_margin | 6 | 0.2988 | 0.2933 | 0.0053 | 2.7612 | 0.0218 | 1.0281 |
| full | 6 | 0.2985 | 0.2935 | 0.0074 | 2.8437 | 0.0224 | 1.0281 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | -90.0 | 98.292 | 0.2975 | 0.2892 | 0.0015 | panda_link6 / obstacle_block | 3.2323 | 0.0218 | 1.0414 |
| trial_001_round_01 | joint_margin | -90.0 | 99.780 | 0.2975 | 0.2892 | 0.0015 | panda_link6 / obstacle_block | 3.2323 | 0.0218 | 1.0414 |
| trial_001_round_01 | full | -90.0 | 102.746 | 0.2975 | 0.2892 | 0.0015 | panda_link6 / obstacle_block | 3.2323 | 0.0218 | 1.0414 |
| trial_002_round_01 | legacy | 0.0 | 99.232 | 0.5509 | 0.2880 | 0.0020 | panda_link6 / obstacle_block | 1.5345 | 0.0218 | 1.0000 |
| trial_002_round_01 | joint_margin | 0.0 | 101.986 | 0.5509 | 0.2880 | 0.0020 | panda_link6 / obstacle_block | 1.5345 | 0.0218 | 1.0000 |
| trial_002_round_01 | full | 0.0 | 104.967 | 0.5509 | 0.2880 | 0.0020 | panda_link6 / obstacle_block | 1.5345 | 0.0218 | 1.0000 |
| trial_003_round_01 | legacy | -90.0 | 98.241 | 0.1161 | 0.3124 | 0.0004 | panda_link6 / obstacle_block | 3.3121 | 0.0218 | 1.0768 |
| trial_003_round_01 | joint_margin | -90.0 | 98.822 | 0.1161 | 0.3124 | 0.0004 | panda_link6 / obstacle_block | 3.3121 | 0.0218 | 1.0768 |
| trial_003_round_01 | full | -90.0 | 101.968 | 0.1161 | 0.3124 | 0.0004 | panda_link6 / obstacle_block | 3.3121 | 0.0218 | 1.0768 |
| trial_004_round_01 | legacy | 90.0 | 97.971 | 0.0659 | 0.2774 | 0.0234 | panda_rightfinger / obstacle_block | 3.8735 | 0.0218 | 1.0000 |
| trial_004_round_01 | joint_margin | 90.0 | 98.301 | 0.0659 | 0.2774 | 0.0234 | panda_rightfinger / obstacle_block | 3.8735 | 0.0218 | 1.0000 |
| trial_004_round_01 | full | 90.0 | 102.245 | 0.0659 | 0.2774 | 0.0234 | panda_rightfinger / obstacle_block | 3.8735 | 0.0218 | 1.0000 |
| trial_005_round_01 | legacy | -90.0 | 97.546 | 0.2150 | 0.3037 | 0.0029 | panda_link6 / obstacle_block | 3.1269 | 0.0218 | 1.0506 |
| trial_005_round_01 | joint_margin | -90.0 | 98.621 | 0.2150 | 0.3037 | 0.0029 | panda_link6 / obstacle_block | 3.1269 | 0.0218 | 1.0506 |
| trial_005_round_01 | full | -90.0 | 101.804 | 0.2150 | 0.3037 | 0.0029 | panda_link6 / obstacle_block | 3.1269 | 0.0218 | 1.0506 |
| trial_006_round_01 | legacy | 0.0 | 98.456 | 0.5475 | 0.2895 | 0.0016 | panda_link6 / obstacle_block | 1.4877 | 0.0218 | 1.0000 |
| trial_006_round_01 | joint_margin | 0.0 | 101.193 | 0.5475 | 0.2895 | 0.0016 | panda_link6 / obstacle_block | 1.4877 | 0.0218 | 1.0000 |
| trial_006_round_01 | full | 90.0 | 104.446 | 0.5455 | 0.2905 | 0.0139 | panda_link6 / obstacle_block | 1.9827 | 0.0258 | 1.0000 |
