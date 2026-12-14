# Grasp Candidate Score Ablation

- Fixed candidate sets: 1
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 0

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 1 | 0.6457 | 0.2827 | 0.0029 | 1.4224 | 0.0218 | 1.0000 |
| joint_margin | 1 | 0.6457 | 0.2827 | 0.0029 | 1.4224 | 0.0218 | 1.0000 |
| full | 1 | 0.6457 | 0.2827 | 0.0029 | 1.4224 | 0.0218 | 1.0000 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 0.0 | 99.287 | 0.6457 | 0.2827 | 0.0029 | panda_link5 / obstacle_block | 1.4224 | 0.0218 | 1.0000 |
| trial_001_round_01 | joint_margin | 0.0 | 102.516 | 0.6457 | 0.2827 | 0.0029 | panda_link5 / obstacle_block | 1.4224 | 0.0218 | 1.0000 |
| trial_001_round_01 | full | 0.0 | 105.487 | 0.6457 | 0.2827 | 0.0029 | panda_link5 / obstacle_block | 1.4224 | 0.0218 | 1.0000 |
