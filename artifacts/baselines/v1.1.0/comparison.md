[简体中文](comparison.zh-CN.md)

# Two pick-and-place workflows on the same RGB-D inputs

Both C++/MTC and Python completed pick, place, retreat and a measured return home on all 70 scenes at `581ee26`. Each snapshot supplied two tasks. With no observed task failures, these results do not distinguish success rates. A separate ten inputs produced 20 successful in-motion stop checks.

| Layout | Backend | Tasks | Median planning calls | Median charged compute (s) | Median controller wait (s) | Min lift (mm) | Max placement error (mm) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| fixed | C++/MTC | 10 | 10 | 13.772 | 100.931 | 120.449 | 0.031 |
| fixed | Python | 10 | 11 | 27.044 | 146.488 | 120.459 | 0.031 |
| random | C++/MTC | 30 | 7 | 10.509 | 101.697 | 120.447 | 2.133 |
| random | Python | 30 | 11 | 27.242 | 142.419 | 120.458 | 2.135 |
| obstacle | C++/MTC | 30 | 7 | 11.319 | 116.041 | 120.446 | 3.217 |
| obstacle | Python | 30 | 9 | 25.279 | 145.603 | 120.449 | 3.218 |

## Interpreting the comparison

- Both workflows used the registered robot model and collision scene. All 70 pairs aligned on measured starting conditions, target snapshot, placement goal, selected grasp ID, budget and first reported numeric settings. [Paired records](paired.csv) link each scene to both outcomes.
- Python selects candidates using geometry and scores. The native workflow generates MTC branches and adds a transfer time check. No pair has a complete matched record of the candidate search order. Full numeric sequences matched in 8 of 70 pairs. Planning stage sequences differed in all 70. Charged time includes search, checks and recovery. These observations support a workflow comparison only. They cannot attribute a speed advantage to a planner.
- All 140 pick-and-place tasks have joint traces with sampling gaps. Do not interpolate path length across those gaps. Every commanded loaded transfer and descent had finite model clearance samples, with minima of 37.028 and 9.390 mm respectively. Sampling cannot establish continuous collision freedom. The initial estimate comes from RGB-D. Gazebo ground truth supports loaded-state handling and independent scoring.
- Both backends demonstrated motion above 0.01 rad before cancellation and independent standstill verification. The shortest observation exceeded one second. The observation window does not measure response latency. The underlying pick task retained its failed outcome for every stop trial. All tests used simulation.

[Summary](records/paired-metrics.csv) · [Control coverage](physical/planning-control-coverage.json)
