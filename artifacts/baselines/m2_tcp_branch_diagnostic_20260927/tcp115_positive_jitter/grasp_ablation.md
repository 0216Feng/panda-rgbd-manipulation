# Grasp Candidate Score Ablation

- Fixed candidate sets: 3
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 0

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 3 | 0.6426 | 0.2818 | 0.0031 | 1.4455 | 0.0218 | 1.0000 |
| joint_margin | 3 | 0.6439 | 0.2821 | 0.0027 | 1.4508 | 0.0218 | 1.0000 |
| full | 3 | 0.6426 | 0.2818 | 0.0031 | 1.4455 | 0.0218 | 1.0000 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 0.0 | 99.277 | 0.6414 | 0.2811 | 0.0029 | panda_link5 / obstacle_block | 1.4426 | 0.0218 | 1.0000 |
| trial_001_round_01 | joint_margin | 0.0 | 102.496 | 0.6454 | 0.2820 | 0.0015 | panda_link5 / obstacle_block | 1.4586 | 0.0218 | 1.0000 |
| trial_001_round_01 | full | 0.0 | 105.440 | 0.6414 | 0.2811 | 0.0029 | panda_link5 / obstacle_block | 1.4426 | 0.0218 | 1.0000 |
| trial_002_round_01 | legacy | 0.0 | 99.284 | 0.6477 | 0.2835 | 0.0035 | panda_link5 / obstacle_block | 1.4292 | 0.0218 | 1.0000 |
| trial_002_round_01 | joint_margin | 0.0 | 102.522 | 0.6477 | 0.2835 | 0.0035 | panda_link5 / obstacle_block | 1.4292 | 0.0218 | 1.0000 |
| trial_002_round_01 | full | 0.0 | 105.534 | 0.6477 | 0.2835 | 0.0035 | panda_link5 / obstacle_block | 1.4292 | 0.0218 | 1.0000 |
| trial_003_round_01 | legacy | 0.0 | 99.266 | 0.6388 | 0.2806 | 0.0030 | panda_link5 / obstacle_block | 1.4647 | 0.0218 | 1.0000 |
| trial_003_round_01 | joint_margin | 0.0 | 102.460 | 0.6388 | 0.2806 | 0.0030 | panda_link5 / obstacle_block | 1.4647 | 0.0218 | 1.0000 |
| trial_003_round_01 | full | 0.0 | 105.414 | 0.6388 | 0.2806 | 0.0030 | panda_link5 / obstacle_block | 1.4647 | 0.0218 | 1.0000 |
