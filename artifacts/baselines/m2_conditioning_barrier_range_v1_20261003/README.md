[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# Barrier Range Diagnosis: Negative Result And Coverage Defect

Date: 2026-10-03. Runtime source: `f626c536e0923fd6587d4578014f9e8fe67d55cf`.
The [predeclared protocol](../../../docs/protocols/conditioning_barrier_range_v1.md)
ran all **18 attempts** in a single bound Release build: original OMPL, wrapper
control and custom objective, each with automatic range or `0.4`, seeds 42/71/103.
The barrier, three joint-space stages, 3 s/stage budget, collision fraction
`0.001`, model, starts/goals and default-off optimizations remained unchanged.

**The tuning target did not pass.** Custom objective plans are 0/3 for both
ranges. No attempt satisfies the measured >=5 mm quality gate. The one original
OMPL task success has clearance **0.000036 m**, not acceptable quality.

## Outcomes And Interpretation

| Range | Mode | Native three-stage plans | >=5 mm quality | Reached pipeline time, mean +/- sample SD (s) |
| --- | --- | --- | --- | --- |
| Auto | Original OMPL | 0/3 | 0/3 | 5.4281 +/- 1.0069 |
| Auto | Wrapper control | 0/3 | 0/3 | 6.0335 +/- 0.0049 |
| Auto | Custom objective | 0/3 | 0/3 | 6.0764 +/- 0.0031 |
| 0.4 | Original OMPL | 1/3 | 0/3 | 6.0123 +/- 3.0115 |
| 0.4 | Wrapper control | 0/3 | 0/3 | 6.0308 +/- 0.0020 |
| 0.4 | Custom objective | 0/3 | 0/3 | 6.0589 +/- 0.0122 |

Times sum only reached native pipeline calls, including failed attempts, not
complete-task duration. Early failures make the timing means incomparable as
successful task performance. Conditional Wilson 95% intervals are 0-56.15% for
0/3, 6.15-79.23% for 1/3; fixed-seed smoke results are not reliability guarantees.

Native task outcomes and missing search coverage

The custom mode reports median new states in the failed transfer increasing
from **99 to 179**, but still no success; total state-cost invocations across all
reached stages increase from **9,701,309 to 10,312,021**. Wrapper-control medians
are 1,087 and 5,411. These are OMPL log counters, not independently measured graph
vertices or evidence that cost overhead alone causes failure.

Observed search work, failed attempts included

## Known Evidence Defect

The six original-OMPL captures do not emit the required search-counter/range
logs at the selected `info` verbosity. V1 therefore marks all six as evidence
faults and **`dataset_valid=false`**. The study-level accepted-plan count cannot
be read as the original planner's native success rate. The native payload in
`capture/trial_008/result.json` really reports SUCCESS, and remains distinct from
its rejected diagnostic observation. The defect is not waived or repaired by
editing measurements. Any subsequent logging change requires a new frozen
protocol/cohort; no original counters are invented or zero-filled.

All twelve wrapper/custom captures have complete search coverage, all failing
at `transfer above place`. Original native failures: four transfer failures and
one pre-grasp failure. No worker timeout or native lifecycle fault occurred.

## Replay And Verification

- All attempt outcomes, including native versus study verdicts.
- Unmodified numeric observations and coverage faults.
- Original study summary, target false and dataset invalid.
- Archive integrity and conditional intervals.
- 499 verified Git source bindings, 24 typed reports.
- Every `capture/trial_001` through `trial_018` includes model inputs, terminal
  owner, launch log, native result and manifest; all worker logs are retained.
- Plot hashes bind normalized inputs and plot script.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/archive_conditioning_barrier_range.py --verify-only \
  --study artifacts/baselines/m2_conditioning_barrier_range_v1_20261003/capture
```

Archive verification proves immutable input/result integrity, **not complete
search coverage**. Machine-root paths and log trailing whitespace are normalized;
original file hashes are recorded. No physical execution, full grasp sequence,
algorithm-quality improvement, clean-environment reproduction or stable v1.1.0
acceptance is claimed. This negative diagnosis is a local development commit,
not a new release candidate. Previous results and thresholds remain unchanged.
