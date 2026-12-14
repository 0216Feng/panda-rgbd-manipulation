# Grasp Candidate Score Ablation

- Fixed candidate sets: 3
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 1

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 3 | 0.3954 | 0.2866 | 0.0213 | 2.1056 | 0.0218 | 1.0000 |
| joint_margin | 3 | 0.4666 | 0.2827 | 0.0157 | 2.1404 | 0.0218 | 1.0361 |
| full | 3 | 0.4478 | 0.2872 | 0.0197 | 2.1390 | 0.0218 | 1.0361 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 0.0 | 98.427 | 0.0626 | 0.3020 | 0.0307 | panda_link5 / obstacle_block | 3.1443 | 0.0218 | 1.0000 |
| trial_001_round_01 | joint_margin | 0.0 | 99.756 | 0.2763 | 0.2905 | 0.0140 | panda_link5 / obstacle_block | 3.2487 | 0.0218 | 1.1084 |
| trial_001_round_01 | full | 0.0 | 103.360 | 0.2763 | 0.2905 | 0.0140 | panda_link5 / obstacle_block | 3.2487 | 0.0218 | 1.1084 |
| trial_002_round_01 | legacy | 0.0 | 99.114 | 0.4769 | 0.2748 | 0.0061 | panda_link5 / obstacle_block | 1.7693 | 0.0218 | 1.0000 |
| trial_002_round_01 | joint_margin | 0.0 | 101.498 | 0.4769 | 0.2748 | 0.0061 | panda_link5 / obstacle_block | 1.7693 | 0.0218 | 1.0000 |
| trial_002_round_01 | full | -90.0 | 104.731 | 0.4196 | 0.2880 | 0.0141 | panda_leftfinger / obstacle_block | 1.7188 | 0.0218 | 1.0000 |
| trial_003_round_01 | legacy | 0.0 | 99.297 | 0.6467 | 0.2829 | 0.0269 | panda_leftfinger / obstacle_block | 1.4032 | 0.0218 | 1.0000 |
| trial_003_round_01 | joint_margin | 0.0 | 102.530 | 0.6467 | 0.2829 | 0.0269 | panda_leftfinger / obstacle_block | 1.4032 | 0.0218 | 1.0000 |
| trial_003_round_01 | full | 0.0 | 106.895 | 0.6474 | 0.2831 | 0.0311 | panda_leftfinger / obstacle_block | 1.4495 | 0.0218 | 1.0000 |
