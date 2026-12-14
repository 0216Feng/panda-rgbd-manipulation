# Grasp Candidate Score Ablation

- Fixed candidate sets: 2
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 1

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 2 | 0.3834 | 0.2958 | 0.0030 | 2.7053 | 0.0239 | 1.0057 |
| joint_margin | 2 | 0.3834 | 0.2958 | 0.0030 | 2.7053 | 0.0239 | 1.0057 |
| full | 2 | 0.3848 | 0.2952 | 0.0128 | 2.9808 | 0.0261 | 1.0057 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 90.0 | 97.994 | 0.2161 | 0.3035 | 0.0029 | panda_hand / obstacle_block | 3.8287 | 0.0261 | 1.0114 |
| trial_001_round_01 | joint_margin | 90.0 | 99.074 | 0.2161 | 0.3035 | 0.0029 | panda_hand / obstacle_block | 3.8287 | 0.0261 | 1.0114 |
| trial_001_round_01 | full | 90.0 | 102.254 | 0.2161 | 0.3035 | 0.0029 | panda_hand / obstacle_block | 3.8287 | 0.0261 | 1.0114 |
| trial_002_round_01 | legacy | 0.0 | 99.207 | 0.5506 | 0.2881 | 0.0030 | panda_link6 / obstacle_block | 1.5819 | 0.0218 | 1.0000 |
| trial_002_round_01 | joint_margin | 0.0 | 101.961 | 0.5506 | 0.2881 | 0.0030 | panda_link6 / obstacle_block | 1.5819 | 0.0218 | 1.0000 |
| trial_002_round_01 | full | 90.0 | 105.611 | 0.5535 | 0.2869 | 0.0226 | panda_link6 / obstacle_block | 2.1329 | 0.0261 | 1.0000 |
