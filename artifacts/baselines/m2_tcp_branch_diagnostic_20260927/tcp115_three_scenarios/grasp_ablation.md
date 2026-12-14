# Grasp Candidate Score Ablation

- Fixed candidate sets: 3
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 0

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 3 | 0.4946 | 0.2880 | 0.0198 | 1.9840 | 0.0218 | 1.0000 |
| joint_margin | 3 | 0.4952 | 0.2882 | 0.0196 | 1.9861 | 0.0218 | 1.0000 |
| full | 3 | 0.4947 | 0.2880 | 0.0200 | 1.9895 | 0.0218 | 1.0000 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 0.0 | 98.460 | 0.1929 | 0.2988 | 0.0264 | panda_link5 / obstacle_block | 3.0763 | 0.0218 | 1.0000 |
| trial_001_round_01 | joint_margin | 0.0 | 99.425 | 0.1929 | 0.2988 | 0.0264 | panda_link5 / obstacle_block | 3.0763 | 0.0218 | 1.0000 |
| trial_001_round_01 | full | 0.0 | 103.732 | 0.1929 | 0.2988 | 0.0264 | panda_link5 / obstacle_block | 3.0763 | 0.0218 | 1.0000 |
| trial_002_round_01 | legacy | 0.0 | 99.273 | 0.6444 | 0.2824 | 0.0032 | panda_link5 / obstacle_block | 1.4526 | 0.0218 | 1.0000 |
| trial_002_round_01 | joint_margin | 0.0 | 102.500 | 0.6463 | 0.2828 | 0.0027 | panda_link5 / obstacle_block | 1.4588 | 0.0218 | 1.0000 |
| trial_002_round_01 | full | 0.0 | 105.477 | 0.6444 | 0.2824 | 0.0032 | panda_link5 / obstacle_block | 1.4526 | 0.0218 | 1.0000 |
| trial_003_round_01 | legacy | 0.0 | 99.287 | 0.6465 | 0.2829 | 0.0298 | panda_link5 / obstacle_block | 1.4231 | 0.0218 | 1.0000 |
| trial_003_round_01 | joint_margin | 0.0 | 102.520 | 0.6465 | 0.2829 | 0.0298 | panda_link5 / obstacle_block | 1.4231 | 0.0218 | 1.0000 |
| trial_003_round_01 | full | 0.0 | 106.858 | 0.6468 | 0.2829 | 0.0303 | panda_link5 / obstacle_block | 1.4395 | 0.0218 | 1.0000 |
