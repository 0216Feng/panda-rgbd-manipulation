# Grasp Candidate Score Ablation

- Fixed candidate sets: 3
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 1

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 3 | 0.1728 | 0.3024 | 0.0025 | 3.4447 | 0.0232 | 1.0356 |
| joint_margin | 3 | 0.2687 | 0.2942 | 0.0016 | 3.7647 | 0.0247 | 1.0587 |
| full | 3 | 0.2687 | 0.2942 | 0.0016 | 3.7647 | 0.0247 | 1.0587 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | 90.0 | 97.930 | 0.1786 | 0.3078 | 0.0033 | panda_link6 / obstacle_block | 3.9558 | 0.0261 | 1.0382 |
| trial_001_round_01 | joint_margin | 90.0 | 98.823 | 0.1786 | 0.3078 | 0.0033 | panda_link6 / obstacle_block | 3.9558 | 0.0261 | 1.0382 |
| trial_001_round_01 | full | 90.0 | 102.067 | 0.1786 | 0.3078 | 0.0033 | panda_link6 / obstacle_block | 3.9558 | 0.0261 | 1.0382 |
| trial_002_round_01 | legacy | -90.0 | 98.248 | 0.0281 | 0.3128 | 0.0030 | panda_link6 / obstacle_block | 3.3138 | 0.0218 | 1.0684 |
| trial_002_round_01 | joint_margin | 90.0 | 99.345 | 0.3158 | 0.2883 | 0.0003 | panda_hand / obstacle_block | 4.2738 | 0.0261 | 1.1380 |
| trial_002_round_01 | full | 90.0 | 102.246 | 0.3158 | 0.2883 | 0.0003 | panda_hand / obstacle_block | 4.2738 | 0.0261 | 1.1380 |
| trial_003_round_01 | legacy | 0.0 | 98.456 | 0.3116 | 0.2865 | 0.0012 | panda_link6 / obstacle_block | 3.0645 | 0.0218 | 1.0000 |
| trial_003_round_01 | joint_margin | 0.0 | 100.014 | 0.3116 | 0.2865 | 0.0012 | panda_link6 / obstacle_block | 3.0645 | 0.0218 | 1.0000 |
| trial_003_round_01 | full | 0.0 | 102.941 | 0.3116 | 0.2865 | 0.0012 | panda_link6 / obstacle_block | 3.0645 | 0.0218 | 1.0000 |
