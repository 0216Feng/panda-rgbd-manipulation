[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioning_barrier_range_v1.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioning_barrier_range_v1.zh-CN.md)

# Barrier Range Diagnosis V1

Predeclared 2026-10-03, before capture. The
[machine protocol](conditioning_barrier_range_v1.json) retains the failed
baseline barrier, seeds 42/71/103 and all three stages. Compare original OMPL,
wrapper with objective disabled, and custom objective in the same Release build.
Each mode uses automatic range (`0`) and a preselected `0.4` state-space range:
**18 attempts**. Mode order rotates; auto starts two seed blocks, tuned starts one.

The prior single-copy logs show approximately 1.73 million custom state-cost
evaluations, 103 reported new states and automatic range 6.712660 in a failed
transfer. This motivates testing expansion distance, not a causal diagnosis.
Native log state/rewire counts are reported counters, not independently audited
graph vertices. Capture actual effective range, exact/approximate outcomes,
callback work and all three-stage/clearance outcomes.

## Fixed Controls And Decision

Keep the barrier, robot/start/goals, seeds, collision segment fraction `0.001`,
policy, defaults and 3 s/stage (14 s/task) budget unchanged; capture timeout 40 s,
worker timeout 100 s. Disable metric cache and single-copy mode in every cell.
Check source, model, install and compiler/object/binary hashes before/after runs.
No retry, fallback, hidden waypoint, larger budget or collision relaxation.
The [pre-capture software checks](conditioning_barrier_range_v1-software.json)
verify the runner and regressions, not native outcomes or release acceptance.

Prospective descriptive target: tuned custom mode must pass at least 2/3
three-stage task plans, at least 2/3 with measured minimum clearance >=5 mm,
and at least one more complete task than its automatic-range mode. Every failure
stays in its denominator; unreached stages and failed metrics stay missing.
Failed-search `inf` final-cost log tokens are retained as unavailable costs,
never used as successful trajectory metrics. Record upstream/control results
without imputing typed custom reports to upstream OMPL.

A pass does not complete fixed-candidate full manipulation, physical success,
controlled framework comparison, clean reproduction or stable v1.1.0 gates.
Do not pool or compare times with earlier builds, and do not retarget prior
negative cache/algorithm studies. Any later tuning needs another dated protocol.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_conditioning_barrier_range.py \
  --output artifacts/runs/conditioning_barrier_range_v1_20261003
```
