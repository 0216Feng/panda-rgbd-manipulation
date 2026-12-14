[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# Returned-Edge Reference Diagnosis

All 18 development attempts are retained at source
`44a1e0682a8134f6c7dde030b96a77eea5d8f580`. The raw and normalized archives
independently passed verification: 537 Git file bindings, 48 typed reports,
unchanged Release objects/binaries, paired model/start/goals and dependencies.
No worker timeout, native lifecycle or evidence fault was observed.
This is **planning-only**, not controller or physical execution.

| Cell | Original integration tasks | Adaptive integration tasks | >=5 mm quality passes, original/adaptive |
| --- | --- | --- | --- |
| Free RRTstar | 3/3 | 3/3 | Unavailable / unavailable |
| Barrier RRTstar | 0/3 | 0/3 | 0/3 / 0/3 |
| Barrier PRM | 3/3 | 2/3 | 1/3 / 1/3 |

The predeclared descriptive reference target passed: **42 positive reports,
2,620 returned edges, zero reference-edge rejections**. Fixed grids used 62,346
density samples and reference adaptive calculations 44,540. Maximum positive
coarse/fine and adaptive/fine relative differences were respectively
`4.114377899828944e-6` and `1.728941780008877e-6`.
Each returned edge uses actual OMPL distance/interpolation; the old common L2
cost stays a separate quantity. Grid steps are 0.001/0.0005 rad with per-edge
thresholds 0.0001/0.001 and 50,000 combined density calls per context.

**Seven whole-task failures remain failures.** All six barrier RRTstar attempts
fail at transfer above place. Trial 14 (adaptive barrier PRM, seed 42) has three
successful planning/reference reports but the downstream common 0.01-rad
trajectory validation rejects transfer above place. Partial clearance of that
failed task is not accepted quality data. Missing/failed task metrics remain
null; free-world clearance is unavailable, not infinite safety. No exact cause
for the downstream rejection is inferred from integral agreement alone.

See all attempts, [summary](capture/summary.json),
[native failure](capture/trial_014/result.json), [archive metadata](archive_manifest.json),
[source bindings](source_bindings.json) and the
[predeclared protocol](../../../docs/protocols/conditioning_reference_v1.json).
All attempts use original 3-second stage budgets and unchanged collision
resolution, scene and quality thresholds. PRM adds obstacle returned-path
coverage; it does not replace failed RRTstar attempts or pool earlier cohorts.

Finite-grid agreement is **not mathematical true-error certification**.
The density/Jacobian kernel is shared. Returned edges may already be subdivided;
this diagnosis does not independently replay all wider online search/rewiring
edges. A unit counterexample retains a narrow peak missed by both integrators.
It proves neither continuous collision freedom nor singularity avoidance.
Search counters exclude post-search reference work; separate audit time is
reported without a speedup claim. Default-off adaptive/reference switches,
cache=0 and single-copy=false remain unchanged. No new candidate, stable tag,
remote upload, general quality improvement or formal gate closure is justified.

Before capture, 1,200 Python and 86 C++ cases passed, plus eight CTest wrappers
(1,286 distinct cases, 1,294 checks). Final archive regression is recorded in
packaging checks; neither run is a clean-environment
reproduction. Verify without rewriting, from a sourced Ubuntu/Jazzy root:

```bash
python3 scripts/archive_conditioning_reference.py \
  --study artifacts/baselines/m2_conditioning_reference_v1_20261003/capture --verify-only
```

Next: controlled complete-task/controller/physics work against the unchanged
[v1.1.0 acceptance plan](../../../docs/releases/v1.1.0-acceptance.md), not further
claims of accuracy or safety from callback reductions. Once a stable version
genuinely completes, write the next version's bilingual acceptance plan before
its formal cohort. This diagnostic does not complete a stable version.
