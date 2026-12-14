[简体中文](README.zh-CN.md) · [Release review](../README.md)

# The custom cost missed its target

On `581ee26`, **65 of 90 planning attempts succeeded**. The other 25 produced no successful plan. There were no native faults, worker timeouts or evidence faults. The two references each succeeded in 24 of 30 trials and the custom objective in 17 of 30, a 23.33 percentage point deficit. All three modes scored 15/15 with PRM. The difference arose in RRT*. Each cell contains only three seeds.

![Planning outcomes by scene and planner](success.svg)

| Mode | Successful plans | Barrier trials meeting 5 mm sampled clearance |
| --- | ---: | ---: |
| Upstream | 24/30 | 5/18 |
| Wrapper control | 24/30 | 4/18 |
| Custom objective | 17/30 | 3/18 |

Across the 17 jointly successful pairs per comparison, the median cost reduction was 0.00330% against upstream and −0.00471% against the wrapper. Both missed the declared 5% target. The implementation and constraint checks establish functionality only. There is no demonstrated performance gain.

## Rechecking the evidence

- The design crossed five tasks, two planners, three modes and seeds 42, 71 and 103. Each stage used a three-second budget with fixed joint endpoints and no trajectory execution. The [registration](registration.json) and [independent audit](independent-audit.json) bind all 90 slots across eight batches. The historical result of 63/90 used MTC 0.1.8. The new installation uses 0.1.4. We draw no causal comparison across environments.
- The [group CSV](groups.csv) reports success rates and mean planning interface time across all attempts. Means for path length, integrated squared acceleration, minimum clearance, maximum joint step, Jacobian condition number and minimum singular value use successful plans only. Missing values are blank. The [trial CSV](measurements.csv) preserves failure reasons. The [summary](summary.json) includes sample counts and dispersion.
- In the [four controls](bounded-controls.json), upstream, wrapper and custom modes planned successfully. A stricter joint margin rejected nine states and yielded the expected failure. Offline scoring of [ten fixed inputs](fixed-scores.json) with legacy, joint margin and full scoring left all top choices unchanged. No new motion or planning was used for that ranking study.
