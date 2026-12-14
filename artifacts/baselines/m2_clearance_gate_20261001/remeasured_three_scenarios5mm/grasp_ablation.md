# Grasp Candidate Score Ablation

- Fixed candidate sets: 3
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 0

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 3 | 0.3956 | 0.2866 | 0.0218 | 2.1148 | 0.0218 | 1.0000 |
| joint_margin | 3 | 0.3956 | 0.2866 | 0.0218 | 2.1148 | 0.0218 | 1.0000 |
| full | 3 | 0.3956 | 0.2866 | 0.0218 | 2.1155 | 0.0218 | 1.0000 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 0.0 | 98.427 | 0.0631 | 0.3021 | 0.0307 | panda_link5 / obstacle_block | 3.1425 | 0.0218 | 1.0000 |
| trial_001_round_01 | joint_margin | 0.0 | 98.743 | 0.0631 | 0.3021 | 0.0307 | panda_link5 / obstacle_block | 3.1425 | 0.0218 | 1.0000 |
| trial_001_round_01 | full | 0.0 | 103.301 | 0.0631 | 0.3021 | 0.0307 | panda_link5 / obstacle_block | 3.1425 | 0.0218 | 1.0000 |
| trial_002_round_01 | legacy | 0.0 | 99.114 | 0.4769 | 0.2748 | 0.0061 | panda_link5 / obstacle_block | 1.7697 | 0.0218 | 1.0000 |
| trial_002_round_01 | joint_margin | 0.0 | 101.498 | 0.4769 | 0.2748 | 0.0061 | panda_link5 / obstacle_block | 1.7697 | 0.0218 | 1.0000 |
| trial_002_round_01 | full | 0.0 | 104.552 | 0.4769 | 0.2748 | 0.0061 | panda_link5 / obstacle_block | 1.7719 | 0.0218 | 1.0000 |
| trial_003_round_01 | legacy | 0.0 | 99.283 | 0.6467 | 0.2829 | 0.0286 | panda_leftfinger / obstacle_block | 1.4321 | 0.0218 | 1.0000 |
| trial_003_round_01 | joint_margin | 0.0 | 102.517 | 0.6467 | 0.2829 | 0.0286 | panda_leftfinger / obstacle_block | 1.4321 | 0.0218 | 1.0000 |
| trial_003_round_01 | full | 0.0 | 106.775 | 0.6467 | 0.2829 | 0.0286 | panda_leftfinger / obstacle_block | 1.4321 | 0.0218 | 1.0000 |
