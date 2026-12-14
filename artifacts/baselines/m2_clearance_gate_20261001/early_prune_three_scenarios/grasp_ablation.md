# Grasp Candidate Score Ablation

- Fixed candidate sets: 2
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 0

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 2 | 0.5243 | 0.2858 | 0.0197 | 1.5524 | 0.0218 | 1.0000 |
| joint_margin | 2 | 0.5243 | 0.2858 | 0.0197 | 1.5524 | 0.0218 | 1.0000 |
| full | 2 | 0.5243 | 0.2858 | 0.0197 | 1.5524 | 0.0218 | 1.0000 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | -90.0 | 99.066 | 0.4027 | 0.2889 | 0.0108 | panda_link6 / static_auxiliary_obstacle | 1.6845 | 0.0218 | 1.0000 |
| trial_001_round_01 | joint_margin | -90.0 | 101.079 | 0.4027 | 0.2889 | 0.0108 | panda_link6 / static_auxiliary_obstacle | 1.6845 | 0.0218 | 1.0000 |
| trial_001_round_01 | full | -90.0 | 104.509 | 0.4027 | 0.2889 | 0.0108 | panda_link6 / static_auxiliary_obstacle | 1.6845 | 0.0218 | 1.0000 |
| trial_002_round_01 | legacy | 0.0 | 99.288 | 0.6459 | 0.2827 | 0.0287 | panda_link5 / obstacle_block | 1.4202 | 0.0218 | 1.0000 |
| trial_002_round_01 | joint_margin | 0.0 | 102.518 | 0.6459 | 0.2827 | 0.0287 | panda_link5 / obstacle_block | 1.4202 | 0.0218 | 1.0000 |
| trial_002_round_01 | full | 0.0 | 106.779 | 0.6459 | 0.2827 | 0.0287 | panda_link5 / obstacle_block | 1.4202 | 0.0218 | 1.0000 |
