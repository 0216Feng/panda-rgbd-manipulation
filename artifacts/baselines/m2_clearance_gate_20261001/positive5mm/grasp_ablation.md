# Grasp Candidate Score Ablation

- Fixed candidate sets: 1
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 1

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 1 | 0.4769 | 0.2748 | 0.0061 | 1.7693 | 0.0218 | 1.0000 |
| joint_margin | 1 | 0.4769 | 0.2748 | 0.0061 | 1.7693 | 0.0218 | 1.0000 |
| full | 1 | 0.4191 | 0.2879 | 0.0142 | 1.7101 | 0.0218 | 1.0000 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 0.0 | 99.114 | 0.4769 | 0.2748 | 0.0061 | panda_link5 / obstacle_block | 1.7693 | 0.0218 | 1.0000 |
| trial_001_round_01 | joint_margin | 0.0 | 101.498 | 0.4769 | 0.2748 | 0.0061 | panda_link5 / obstacle_block | 1.7693 | 0.0218 | 1.0000 |
| trial_001_round_01 | full | -90.0 | 104.740 | 0.4191 | 0.2879 | 0.0142 | panda_link5 / obstacle_block | 1.7101 | 0.0218 | 1.0000 |
