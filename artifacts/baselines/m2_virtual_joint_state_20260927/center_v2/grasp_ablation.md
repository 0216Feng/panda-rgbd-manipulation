# Grasp Candidate Score Ablation

- Fixed candidate sets: 1
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 0

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 1 | 0.2517 | 0.2986 | 0.0000 | 3.8547 | 0.0261 | 1.0474 |
| joint_margin | 1 | 0.2517 | 0.2986 | 0.0000 | 3.8547 | 0.0261 | 1.0474 |
| full | 1 | 0.2517 | 0.2986 | 0.0000 | 3.8547 | 0.0261 | 1.0474 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 90.0 | 97.980 | 0.2517 | 0.2986 | 0.0000 |  /  | 3.8547 | 0.0261 | 1.0474 |
| trial_001_round_01 | joint_margin | 90.0 | 99.238 | 0.2517 | 0.2986 | 0.0000 |  /  | 3.8547 | 0.0261 | 1.0474 |
| trial_001_round_01 | full | 90.0 | 102.224 | 0.2517 | 0.2986 | 0.0000 |  /  | 3.8547 | 0.0261 | 1.0474 |
