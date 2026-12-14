# Grasp Candidate Score Ablation

- Fixed candidate sets: 3
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 0

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 3 | 0.4886 | 0.3021 | 0.1232 | 1.5880 | 0.0222 | 1.0000 |
| joint_margin | 3 | 0.4886 | 0.3021 | 0.1232 | 1.5880 | 0.0222 | 1.0000 |
| full | 3 | 0.4886 | 0.3021 | 0.1232 | 1.5880 | 0.0222 | 1.0000 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 0.0 | 99.182 | 0.4913 | 0.3018 | 0.1074 | panda_link5 / obstacle_block | 1.6323 | 0.0228 | 1.0000 |
| trial_001_round_01 | joint_margin | 0.0 | 101.639 | 0.4913 | 0.3018 | 0.1074 | panda_link5 / obstacle_block | 1.6323 | 0.0228 | 1.0000 |
| trial_001_round_01 | full | 0.0 | 110.025 | 0.4913 | 0.3018 | 0.1074 | panda_link5 / obstacle_block | 1.6323 | 0.0228 | 1.0000 |
| trial_002_round_01 | legacy | 0.0 | 99.260 | 0.4932 | 0.3063 | 0.1206 | panda_link5 / obstacle_block | 1.4803 | 0.0218 | 1.0000 |
| trial_002_round_01 | joint_margin | 0.0 | 101.726 | 0.4932 | 0.3063 | 0.1206 | panda_link5 / obstacle_block | 1.4803 | 0.0218 | 1.0000 |
| trial_002_round_01 | full | 0.0 | 110.818 | 0.4932 | 0.3063 | 0.1206 | panda_link5 / obstacle_block | 1.4803 | 0.0218 | 1.0000 |
| trial_003_round_01 | legacy | 0.0 | 99.172 | 0.4814 | 0.2982 | 0.1417 | panda_hand / obstacle_block | 1.6514 | 0.0220 | 1.0000 |
| trial_003_round_01 | joint_margin | 0.0 | 101.579 | 0.4814 | 0.2982 | 0.1417 | panda_hand / obstacle_block | 1.6514 | 0.0220 | 1.0000 |
| trial_003_round_01 | full | 0.0 | 111.647 | 0.4814 | 0.2982 | 0.1417 | panda_hand / obstacle_block | 1.6514 | 0.0220 | 1.0000 |
