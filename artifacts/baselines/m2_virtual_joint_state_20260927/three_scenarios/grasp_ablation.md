# Grasp Candidate Score Ablation

- Fixed candidate sets: 2
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 0

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 2 | 0.3843 | 0.2957 | 0.0000 | 2.7251 | 0.0218 | 1.0931 |
| joint_margin | 2 | 0.3843 | 0.2957 | 0.0000 | 2.7251 | 0.0218 | 1.0931 |
| full | 2 | 0.3843 | 0.2957 | 0.0000 | 2.7251 | 0.0218 | 1.0931 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 0.0 | 98.036 | 0.2184 | 0.3032 | 0.0000 |  /  | 3.9209 | 0.0218 | 1.1861 |
| trial_001_round_01 | joint_margin | 0.0 | 99.128 | 0.2184 | 0.3032 | 0.0000 |  /  | 3.9209 | 0.0218 | 1.1861 |
| trial_001_round_01 | full | 0.0 | 102.161 | 0.2184 | 0.3032 | 0.0000 |  /  | 3.9209 | 0.0218 | 1.1861 |
| trial_002_round_01 | legacy | 0.0 | 99.234 | 0.5503 | 0.2882 | 0.0000 |  /  | 1.5292 | 0.0218 | 1.0000 |
| trial_002_round_01 | joint_margin | 0.0 | 101.985 | 0.5503 | 0.2882 | 0.0000 |  /  | 1.5292 | 0.0218 | 1.0000 |
| trial_002_round_01 | full | 0.0 | 104.867 | 0.5503 | 0.2882 | 0.0000 |  /  | 1.5292 | 0.0218 | 1.0000 |
