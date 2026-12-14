# Grasp Candidate Score Ablation

- Fixed candidate sets: 37
- Profiles: legacy, joint_margin, full
- Full-profile selections changed from legacy: 15

Only candidates that passed collision-aware OMPL/Cartesian validation and enabled endpoint gates are ranked. This is an offline policy comparison; it does not claim additional physical trials.

## Selected Candidate Means

| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| legacy | 37 | 0.4571 | 0.2902 | 4858630094222475072303472642089289442347345097026420742048140122974123235000937422662309106279212278576580144174313647536458982535166664430370895454230154750728458572450251065574729482695847080354372593877105469802040460710080045276769445913786900272438859770116122016201791745035964676401560307580855648256.0000 | 2.0666 | 0.0226 | 1.0200 |
| joint_margin | 37 | 0.4571 | 0.2902 | 4858630094222475072303472642089289442347345097026420742048140122974123235000937422662309106279212278576580144174313647536458982535166664430370895454230154750728458572450251065574729482695847080354372593877105469802040460710080045276769445913786900272438859770116122016201791745035964676401560307580855648256.0000 | 2.0666 | 0.0226 | 1.0200 |
| full | 37 | 0.4522 | 0.2905 | 4858630094222475072303472642089289442347345097026420742048140122974123235000937422662309106279212278576580144174313647536458982535166664430370895454230154750728458572450251065574729482695847080354372593877105469802040460710080045276769445913786900272438859770116122016201791745035964676401560307580855648256.0000 | 2.3256 | 0.0234 | 1.0199 |

## Rank-One Selections

| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| trial_001_round_01 | legacy | -90.0 | 97.681 | 0.0759 | 0.3100 | 0.0034 | panda_link5 / obstacle_block | 4.4510 | 0.0261 | 1.2715 |
| trial_001_round_01 | joint_margin | -90.0 | 98.061 | 0.0759 | 0.3100 | 0.0034 | panda_link5 / obstacle_block | 4.4510 | 0.0261 | 1.2715 |
| trial_001_round_01 | full | -90.0 | 101.331 | 0.0759 | 0.3100 | 0.0034 | panda_link5 / obstacle_block | 4.4510 | 0.0261 | 1.2715 |
| trial_002_round_01 | legacy | 90.0 | 98.771 | 0.5706 | 0.2792 | 0.0142 | panda_link6 / obstacle_block | 2.2777 | 0.0261 | 1.0000 |
| trial_002_round_01 | joint_margin | 90.0 | 101.623 | 0.5706 | 0.2792 | 0.0142 | panda_link6 / obstacle_block | 2.2777 | 0.0261 | 1.0000 |
| trial_002_round_01 | full | 90.0 | 105.123 | 0.5706 | 0.2792 | 0.0142 | panda_link6 / obstacle_block | 2.2777 | 0.0261 | 1.0000 |
| trial_003_round_01 | legacy | 0.0 | 99.268 | 0.5372 | 0.2946 | 0.0044 | panda_link6 / obstacle_block | 1.4623 | 0.0218 | 1.0000 |
| trial_003_round_01 | joint_margin | 0.0 | 101.954 | 0.5372 | 0.2946 | 0.0044 | panda_link6 / obstacle_block | 1.4623 | 0.0218 | 1.0000 |
| trial_003_round_01 | full | -90.0 | 105.326 | 0.2951 | 0.2678 | 0.0557 | panda_link7 / obstacle_block | 3.0454 | 0.0218 | 1.0000 |
| trial_004_round_01 | legacy | 0.0 | 98.111 | 0.2374 | 0.3095 | 0.0013 | panda_link6 / obstacle_block | 3.7725 | 0.0218 | 1.1413 |
| trial_004_round_01 | joint_margin | 0.0 | 99.298 | 0.2374 | 0.3095 | 0.0013 | panda_link6 / obstacle_block | 3.7725 | 0.0218 | 1.1413 |
| trial_004_round_01 | full | 0.0 | 102.459 | 0.2374 | 0.3095 | 0.0013 | panda_link6 / obstacle_block | 3.7725 | 0.0218 | 1.1413 |
| trial_005_round_01 | legacy | 0.0 | 99.107 | 0.5119 | 0.2859 | 0.0109 | panda_link6 / obstacle_block | 1.7846 | 0.0218 | 1.0000 |
| trial_005_round_01 | joint_margin | 0.0 | 101.667 | 0.5119 | 0.2859 | 0.0109 | panda_link6 / obstacle_block | 1.7846 | 0.0218 | 1.0000 |
| trial_005_round_01 | full | 90.0 | 105.481 | 0.5414 | 0.2894 | 0.0217 | panda_link6 / obstacle_block | 2.2201 | 0.0261 | 1.0000 |
| trial_006_round_01 | legacy | -90.0 | 98.238 | 0.0861 | 0.3059 | 0.0050 | panda_link6 / obstacle_block | 3.3387 | 0.0218 | 1.0785 |
| trial_006_round_01 | joint_margin | -90.0 | 98.668 | 0.0861 | 0.3059 | 0.0050 | panda_link6 / obstacle_block | 3.3387 | 0.0218 | 1.0785 |
| trial_006_round_01 | full | -90.0 | 101.977 | 0.0861 | 0.3059 | 0.0050 | panda_link6 / obstacle_block | 3.3387 | 0.0218 | 1.0785 |
| trial_007_round_01 | legacy | 0.0 | 99.265 | 0.5375 | 0.2950 | 0.0113 | panda_link6 / obstacle_block | 1.4675 | 0.0218 | 1.0000 |
| trial_007_round_01 | joint_margin | 0.0 | 101.952 | 0.5375 | 0.2950 | 0.0113 | panda_link6 / obstacle_block | 1.4675 | 0.0218 | 1.0000 |
| trial_007_round_01 | full | 0.0 | 105.468 | 0.5375 | 0.2950 | 0.0113 | panda_link6 / obstacle_block | 1.4675 | 0.0218 | 1.0000 |
| trial_008_round_01 | legacy | 0.0 | 98.376 | 0.0398 | 0.3020 | 0.0016 | panda_link6 / obstacle_block | 3.2019 | 0.0218 | 1.0000 |
| trial_008_round_01 | joint_margin | 0.0 | 98.575 | 0.0398 | 0.3020 | 0.0016 | panda_link6 / obstacle_block | 3.2019 | 0.0218 | 1.0000 |
| trial_008_round_01 | full | 0.0 | 101.678 | 0.0398 | 0.3020 | 0.0016 | panda_link6 / obstacle_block | 3.2019 | 0.0218 | 1.0000 |
| trial_009_round_01 | legacy | 90.0 | 98.701 | 0.5891 | 0.2730 | 0.0262 | panda_link6 / obstacle_block | 2.4170 | 0.0261 | 1.0000 |
| trial_009_round_01 | joint_margin | 90.0 | 101.646 | 0.5891 | 0.2730 | 0.0262 | panda_link6 / obstacle_block | 2.4170 | 0.0261 | 1.0000 |
| trial_009_round_01 | full | 90.0 | 105.685 | 0.5891 | 0.2730 | 0.0262 | panda_link6 / obstacle_block | 2.4170 | 0.0261 | 1.0000 |
| trial_010_round_01 | legacy | -90.0 | 98.140 | 0.1447 | 0.3038 | 0.0018 | panda_link6 / obstacle_block | 3.5243 | 0.0218 | 1.1531 |
| trial_010_round_01 | joint_margin | -90.0 | 98.863 | 0.1447 | 0.3038 | 0.0018 | panda_link6 / obstacle_block | 3.5243 | 0.0218 | 1.1531 |
| trial_010_round_01 | full | -90.0 | 101.993 | 0.1447 | 0.3038 | 0.0018 | panda_link6 / obstacle_block | 3.5243 | 0.0218 | 1.1531 |
| trial_011_round_01 | legacy | 0.0 | 99.255 | 0.5455 | 0.2907 | 0.0034 | panda_link6 / obstacle_block | 1.4872 | 0.0218 | 1.0000 |
| trial_011_round_01 | joint_margin | 0.0 | 101.983 | 0.5455 | 0.2907 | 0.0034 | panda_link6 / obstacle_block | 1.4872 | 0.0218 | 1.0000 |
| trial_011_round_01 | full | 90.0 | 105.231 | 0.5421 | 0.2924 | 0.0136 | panda_link6 / obstacle_block | 1.9904 | 0.0260 | 1.0000 |
| trial_012_round_01 | legacy | 0.0 | 99.198 | 0.5428 | 0.2869 | 0.0034 | panda_link6 / obstacle_block | 1.6013 | 0.0218 | 1.0000 |
| trial_012_round_01 | joint_margin | 0.0 | 101.912 | 0.5428 | 0.2869 | 0.0034 | panda_link6 / obstacle_block | 1.6013 | 0.0218 | 1.0000 |
| trial_012_round_01 | full | 90.0 | 105.050 | 0.5567 | 0.2850 | 0.0133 | panda_link6 / obstacle_block | 2.3108 | 0.0261 | 1.0000 |
| trial_013_round_01 | legacy | 0.0 | 99.246 | 0.5217 | 0.2965 | 0.0173 | panda_link6 / obstacle_block | 1.5053 | 0.0218 | 1.0000 |
| trial_013_round_01 | joint_margin | 0.0 | 101.854 | 0.5217 | 0.2965 | 0.0173 | panda_link6 / obstacle_block | 1.5053 | 0.0218 | 1.0000 |
| trial_013_round_01 | full | 0.0 | 105.687 | 0.5217 | 0.2965 | 0.0173 | panda_link6 / obstacle_block | 1.5053 | 0.0218 | 1.0000 |
| trial_014_round_01 | legacy | 180.0 | 97.893 | 0.0823 | 0.2549 | 0.0000 | panda_hand / obstacle_block | 3.8476 | 0.0261 | 1.0000 |
| trial_014_round_01 | joint_margin | 180.0 | 98.305 | 0.0823 | 0.2549 | 0.0000 | panda_hand / obstacle_block | 3.8476 | 0.0261 | 1.0000 |
| trial_014_round_01 | full | 180.0 | 100.855 | 0.0823 | 0.2549 | 0.0000 | panda_hand / obstacle_block | 3.8476 | 0.0261 | 1.0000 |
| trial_015_round_01 | legacy | -90.0 | 98.217 | 0.0431 | 0.3097 | 0.0024 | panda_link6 / obstacle_block | 3.3697 | 0.0261 | 1.0837 |
| trial_015_round_01 | joint_margin | -90.0 | 98.433 | 0.0431 | 0.3097 | 0.0024 | panda_link6 / obstacle_block | 3.3697 | 0.0261 | 1.0837 |
| trial_015_round_01 | full | -90.0 | 101.650 | 0.0431 | 0.3097 | 0.0024 | panda_link6 / obstacle_block | 3.3697 | 0.0261 | 1.0837 |
| trial_016_round_01 | legacy | 0.0 | 99.183 | 0.5273 | 0.2925 | 0.0196 | panda_link6 / obstacle_block | 1.6306 | 0.0218 | 1.0000 |
| trial_016_round_01 | joint_margin | 0.0 | 101.820 | 0.5273 | 0.2925 | 0.0196 | panda_link6 / obstacle_block | 1.6306 | 0.0218 | 1.0000 |
| trial_016_round_01 | full | 0.0 | 105.725 | 0.5273 | 0.2925 | 0.0196 | panda_link6 / obstacle_block | 1.6306 | 0.0218 | 1.0000 |
| trial_017_round_01 | legacy | 90.0 | 98.832 | 0.5594 | 0.2833 | 0.0119 | panda_link6 / obstacle_block | 2.1554 | 0.0218 | 1.0000 |
| trial_017_round_01 | joint_margin | 90.0 | 101.629 | 0.5594 | 0.2833 | 0.0119 | panda_link6 / obstacle_block | 2.1554 | 0.0218 | 1.0000 |
| trial_017_round_01 | full | 90.0 | 105.058 | 0.5594 | 0.2833 | 0.0119 | panda_link6 / obstacle_block | 2.1554 | 0.0218 | 1.0000 |
| trial_018_round_01 | legacy | 0.0 | 99.225 | 0.5374 | 0.2936 | 0.0027 | panda_link6 / obstacle_block | 1.5492 | 0.0218 | 1.0000 |
| trial_018_round_01 | joint_margin | 0.0 | 101.913 | 0.5374 | 0.2936 | 0.0027 | panda_link6 / obstacle_block | 1.5492 | 0.0218 | 1.0000 |
| trial_018_round_01 | full | 90.0 | 105.093 | 0.5369 | 0.2950 | 0.0122 | panda_link6 / obstacle_block | 2.1226 | 0.0218 | 1.0000 |
| trial_019_round_01 | legacy | 0.0 | 99.223 | 0.5392 | 0.2931 | 0.0020 | panda_link6 / obstacle_block | 1.5536 | 0.0218 | 1.0000 |
| trial_019_round_01 | joint_margin | 0.0 | 101.919 | 0.5392 | 0.2931 | 0.0020 | panda_link6 / obstacle_block | 1.5536 | 0.0218 | 1.0000 |
| trial_019_round_01 | full | 90.0 | 105.057 | 0.5378 | 0.2948 | 0.0114 | panda_link6 / obstacle_block | 2.1159 | 0.0218 | 1.0000 |
| trial_020_round_01 | legacy | 0.0 | 99.230 | 0.5413 | 0.2929 | 0.0050 | panda_link6 / obstacle_block | 1.5397 | 0.0218 | 1.0000 |
| trial_020_round_01 | joint_margin | 0.0 | 101.936 | 0.5413 | 0.2929 | 0.0050 | panda_link6 / obstacle_block | 1.5397 | 0.0218 | 1.0000 |
| trial_020_round_01 | full | 90.0 | 105.256 | 0.5411 | 0.2930 | 0.0158 | panda_link6 / obstacle_block | 2.1631 | 0.0218 | 1.0000 |
| trial_021_round_01 | legacy | 0.0 | 99.200 | 0.5603 | 0.2802 | 0.0005 | panda_link6 / obstacle_block | 1.5999 | 0.0218 | 1.0000 |
| trial_021_round_01 | joint_margin | 0.0 | 102.002 | 0.5603 | 0.2802 | 0.0005 | panda_link6 / obstacle_block | 1.5999 | 0.0218 | 1.0000 |
| trial_021_round_01 | full | 90.0 | 105.113 | 0.5639 | 0.2810 | 0.0132 | panda_link6 / obstacle_block | 2.1733 | 0.0218 | 1.0000 |
| trial_022_round_01 | legacy | 0.0 | 99.219 | 0.5472 | 0.2899 | 0.0020 | panda_link6 / obstacle_block | 1.5620 | 0.0218 | 1.0000 |
| trial_022_round_01 | joint_margin | 0.0 | 101.955 | 0.5472 | 0.2899 | 0.0020 | panda_link6 / obstacle_block | 1.5620 | 0.0218 | 1.0000 |
| trial_022_round_01 | full | 90.0 | 105.079 | 0.5441 | 0.2914 | 0.0120 | panda_link6 / obstacle_block | 2.1326 | 0.0218 | 1.0000 |
| trial_023_round_01 | legacy | 0.0 | 99.222 | 0.5551 | 0.2857 | 0.0053 | panda_link6 / obstacle_block | 1.5562 | 0.0218 | 1.0000 |
| trial_023_round_01 | joint_margin | 0.0 | 101.997 | 0.5551 | 0.2857 | 0.0053 | panda_link6 / obstacle_block | 1.5562 | 0.0218 | 1.0000 |
| trial_023_round_01 | full | 90.0 | 105.354 | 0.5566 | 0.2851 | 0.0183 | panda_link6 / obstacle_block | 2.2103 | 0.0218 | 1.0000 |
| trial_024_round_01 | legacy | 0.0 | 99.061 | 0.5307 | 0.2779 | 0.0247 | panda_link6 / obstacle_block | 1.8788 | 0.0218 | 1.0000 |
| trial_024_round_01 | joint_margin | 0.0 | 101.714 | 0.5307 | 0.2779 | 0.0247 | panda_link6 / obstacle_block | 1.8788 | 0.0218 | 1.0000 |
| trial_024_round_01 | full | 0.0 | 105.729 | 0.5307 | 0.2779 | 0.0247 | panda_link6 / obstacle_block | 1.8788 | 0.0218 | 1.0000 |
| trial_025_round_01 | legacy | 90.0 | 98.864 | 0.5415 | 0.2927 | 0.0089 | panda_link6 / obstacle_block | 2.0915 | 0.0218 | 1.0000 |
| trial_025_round_01 | joint_margin | 90.0 | 101.572 | 0.5415 | 0.2927 | 0.0089 | panda_link6 / obstacle_block | 2.0915 | 0.0218 | 1.0000 |
| trial_025_round_01 | full | 90.0 | 104.945 | 0.5415 | 0.2927 | 0.0089 | panda_link6 / obstacle_block | 2.0915 | 0.0218 | 1.0000 |
| trial_026_round_01 | legacy | 0.0 | 99.230 | 0.5299 | 0.2955 | 0.0037 | panda_link6 / obstacle_block | 1.5399 | 0.0218 | 1.0000 |
| trial_026_round_01 | joint_margin | 0.0 | 101.879 | 0.5299 | 0.2955 | 0.0037 | panda_link6 / obstacle_block | 1.5399 | 0.0218 | 1.0000 |
| trial_026_round_01 | full | 90.0 | 105.104 | 0.5295 | 0.2965 | 0.0129 | panda_link6 / obstacle_block | 2.1283 | 0.0218 | 1.0000 |
| trial_027_round_01 | legacy | 0.0 | 99.236 | 0.5574 | 0.2841 | 0.0061 | panda_link6 / obstacle_block | 1.5228 | 0.0218 | 1.0000 |
| trial_027_round_01 | joint_margin | 0.0 | 102.023 | 0.5574 | 0.2841 | 0.0061 | panda_link6 / obstacle_block | 1.5228 | 0.0218 | 1.0000 |
| trial_027_round_01 | full | 90.0 | 105.382 | 0.5645 | 0.2813 | 0.0190 | panda_link6 / obstacle_block | 2.2269 | 0.0261 | 1.0005 |
| trial_028_round_01 | legacy | 0.0 | 99.113 | 0.5257 | 0.2859 | 0.0110 | panda_leftfinger / obstacle_block | 1.7688 | 0.0224 | 1.0017 |
| trial_028_round_01 | joint_margin | 0.0 | 101.742 | 0.5257 | 0.2859 | 0.0110 | panda_leftfinger / obstacle_block | 1.7688 | 0.0224 | 1.0017 |
| trial_028_round_01 | full | 90.0 | 105.365 | 0.5370 | 0.2951 | 0.0171 | panda_link6 / obstacle_block | 2.0625 | 0.0261 | 1.0000 |
| trial_029_round_01 | legacy | 0.0 | 99.066 | 0.5073 | 0.2824 | 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.0000 |  /  | 1.8630 | 0.0222 | 1.0031 |
| trial_029_round_01 | joint_margin | 0.0 | 101.602 | 0.5073 | 0.2824 | 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.0000 |  /  | 1.8630 | 0.0222 | 1.0031 |
| trial_029_round_01 | full | 0.0 | 114.426 | 0.5073 | 0.2824 | 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.0000 |  /  | 1.8630 | 0.0222 | 1.0031 |
| trial_030_round_01 | legacy | 0.0 | 99.183 | 0.5215 | 0.2961 | 0.0006 | panda_link6 / obstacle_block | 1.6280 | 0.0225 | 1.0000 |
| trial_030_round_01 | joint_margin | 0.0 | 101.791 | 0.5215 | 0.2961 | 0.0006 | panda_link6 / obstacle_block | 1.6280 | 0.0225 | 1.0000 |
| trial_030_round_01 | full | 0.0 | 104.779 | 0.5215 | 0.2961 | 0.0006 | panda_link6 / obstacle_block | 1.6280 | 0.0225 | 1.0000 |
| trial_031_round_01 | legacy | 0.0 | 99.231 | 0.5408 | 0.2710 | 0.0003 | panda_link6 / obstacle_block | 1.5317 | 0.0218 | 1.0022 |
| trial_031_round_01 | joint_margin | 0.0 | 101.935 | 0.5408 | 0.2710 | 0.0003 | panda_link6 / obstacle_block | 1.5317 | 0.0218 | 1.0022 |
| trial_031_round_01 | full | 90.0 | 105.421 | 0.5387 | 0.2943 | 0.0183 | panda_link6 / obstacle_block | 2.0751 | 0.0261 | 1.0000 |
| trial_032_round_01 | legacy | 90.0 | 98.781 | 0.5657 | 0.2803 | 0.0147 | panda_link6 / obstacle_block | 2.2529 | 0.0261 | 1.0000 |
| trial_032_round_01 | joint_margin | 90.0 | 101.609 | 0.5657 | 0.2803 | 0.0147 | panda_link6 / obstacle_block | 2.2529 | 0.0261 | 1.0000 |
| trial_032_round_01 | full | 90.0 | 105.146 | 0.5657 | 0.2803 | 0.0147 | panda_link6 / obstacle_block | 2.2529 | 0.0261 | 1.0000 |
| trial_033_round_01 | legacy | 0.0 | 99.259 | 0.5435 | 0.2917 | 0.0053 | panda_link6 / obstacle_block | 1.4764 | 0.0218 | 1.0000 |
| trial_033_round_01 | joint_margin | 0.0 | 101.977 | 0.5435 | 0.2917 | 0.0053 | panda_link6 / obstacle_block | 1.4764 | 0.0218 | 1.0000 |
| trial_033_round_01 | full | 90.0 | 105.575 | 0.5501 | 0.2886 | 0.0220 | panda_link6 / obstacle_block | 2.1419 | 0.0261 | 1.0000 |
| trial_034_round_01 | legacy | 0.0 | 99.250 | 0.5539 | 0.2862 | 0.0066 | panda_link6 / obstacle_block | 1.4950 | 0.0218 | 1.0000 |
| trial_034_round_01 | joint_margin | 0.0 | 102.019 | 0.5539 | 0.2862 | 0.0066 | panda_link6 / obstacle_block | 1.4950 | 0.0218 | 1.0000 |
| trial_034_round_01 | full | 0.0 | 105.209 | 0.5539 | 0.2862 | 0.0066 | panda_link6 / obstacle_block | 1.4950 | 0.0218 | 1.0000 |
| trial_035_round_01 | legacy | 0.0 | 99.185 | 0.4845 | 0.2999 | 0.0095 | panda_link6 / obstacle_block | 1.6238 | 0.0236 | 1.0000 |
| trial_035_round_01 | joint_margin | 0.0 | 101.608 | 0.4845 | 0.2999 | 0.0095 | panda_link6 / obstacle_block | 1.6238 | 0.0236 | 1.0000 |
| trial_035_round_01 | full | 0.0 | 105.084 | 0.4845 | 0.2999 | 0.0095 | panda_link6 / obstacle_block | 1.6238 | 0.0236 | 1.0000 |
| trial_036_round_01 | legacy | 0.0 | 99.179 | 0.5459 | 0.2906 | 0.0116 | panda_link6 / obstacle_block | 1.6358 | 0.0218 | 1.0015 |
| trial_036_round_01 | joint_margin | 0.0 | 101.909 | 0.5459 | 0.2906 | 0.0116 | panda_link6 / obstacle_block | 1.6358 | 0.0218 | 1.0015 |
| trial_036_round_01 | full | 0.0 | 105.397 | 0.5459 | 0.2906 | 0.0116 | panda_link6 / obstacle_block | 1.6358 | 0.0218 | 1.0015 |
| trial_037_round_01 | legacy | 0.0 | 99.247 | 0.5303 | 0.2949 | 0.0027 | panda_link6 / obstacle_block | 1.5008 | 0.0218 | 1.0045 |
| trial_037_round_01 | joint_margin | 0.0 | 101.898 | 0.5303 | 0.2949 | 0.0027 | panda_link6 / obstacle_block | 1.5008 | 0.0218 | 1.0045 |
| trial_037_round_01 | full | 0.0 | 104.981 | 0.5303 | 0.2949 | 0.0027 | panda_link6 / obstacle_block | 1.5008 | 0.0218 | 1.0045 |
