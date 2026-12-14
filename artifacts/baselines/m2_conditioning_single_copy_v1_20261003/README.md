[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Paired Single-Copy Release Diagnosis

2026-10-03, runtime `f6b87d34b7271e5379c574283d940096377b26e2`.
The predeclared [protocol](../../../docs/protocols/conditioning_single_copy_v1.md)
completed all 12 attempts. This is a **small planning-only timing diagnosis**,
not a physical, algorithm-quality or stable-release acceptance cohort.

## Results

| Metric | Two state copies | Single state copy |
| --- | ---: | ---: |
| Complete three-stage task plans | 3/6 | 3/6 |
| Free-space tasks | 3/3 | 3/3 |
| Barrier tasks | 0/3 | 0/3 |
| Typed pipeline reports | 15 | 15 |
| Metric invocations | 25,929,317 | 27,278,683 |
| Summed nested metric elapsed time | 40.9330 s | 40.7350 s |
| Summed solve wall time | 45.3298 s | 45.4862 s |
| Sampled exact parity checks | 0 | 106,550 |
| Parity differences | 0 | 0 |

All **15 matched call means** are included, even from failed tasks. Median
metric-duration reduction is **6.9059%**, exceeding the prospective 5% target,
with no task-plan success loss. The descriptive diagnostic target passes.
One matched call is slower. Sample sets can differ under wall-clock search;
elapsed sums are nested, not additive or CPU utilization. This is not a causal
estimate or evidence of improved task duration or obstacle planning.

![All task outcomes](figures/outcomes.png)

![Matched call measurements](figures/matched_timing.png)

## Correctness And Evidence

- Both modes share one Release build (`-O3 -DNDEBUG`, no fast-math), with cache
  disabled, fixed fixtures/seeds/policy/goal and unchanged planning budgets.
- The optional callback evaluates its own RobotState; every 256th computation
  reruns the by-value reference before local cache updates. Independent trajectory
  auditing remains by-value; no shared mutable state or collision-cache shortcut.
- Before/after each trial, compiler-command, object and installed-binary hashes
  match. The capture binds installed binaries, dependencies and collision models.
  Compiler commands plus hashes bind a local build, not clean reproduction.
- Strict CLI verification checks **342 Git file bindings**, native task payloads
  against actual launch logs, worker outcomes, launch termination and typed
  counters. The normalized archive was independently reverified.
- Retain all six barrier failures at `transfer above place`, with failed metrics
  missing rather than zero-filled. Barrier-quality passes remain 0/3 in each mode.
- [Callback CSV](callback_measurements.csv), [summary](capture/summary.json),
  [frozen source/build manifest](capture/study_manifest.json),
  [bindings](source_bindings.json), [original hashes](archive_manifest.json),
  [plot provenance](figures/plot_manifest.json) and all scrubbed native/worker logs
  remain available. Redaction/formatting does not alter numbers or failure outcomes.

Runtime [prechecks](../../../docs/protocols/conditioning_single_copy_v1-software.json)
pass 1,075 checks (1,069 distinct); later packaging results are separate in
[packaging checks](packaging_checks.json). Payload unit tests use compact native
JSON fixtures because Docker excludes logs; actual logs are verified by the CLI,
not inferred from those unit fixtures.

## Boundaries And Next Work

Default single-copy and cache settings remain **off**. This diagnoses only an
optional callback path. Historical compiler profiles were not captured; do not
compare these times with earlier cache/profile/90-trial cohorts or pool them.
Their negative outcomes and original thresholds remain unchanged.

No physical execution, full manipulation sequence, controlled Python/MTC
comparison, clean-environment reproduction, general performance improvement or
stable v1.1.0 acceptance is established. Next isolate the obstacle-transfer
failure against original/control/custom modes in one optimized build, then
preregister broader algorithm-quality and full-task validation. Keep the existing
[stable gates](../../../docs/releases/v1.1.0-acceptance.md).
