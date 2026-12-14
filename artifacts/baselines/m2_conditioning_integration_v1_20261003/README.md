[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# Adaptive Edge-Cost Diagnosis

All 12 development attempts are retained. Source `3ef044a6901c0120ff88e9b05db652450fc0b28b`,
357 verified Git file bindings, 30 typed pipeline reports; raw and normalized
captures independently verified. No worker timeout, native lifecycle or evidence
fault was observed. This is **planning-only**, not a physical or stable cohort.

| Mode | Free task | Barrier task | Barrier >=5 mm quality passes |
| --- | --- | --- | --- |
| Original dense edge integral | 3/3 | 0/3 | 0/3 |
| Opt-in adaptive edge integral | 3/3 | 0/3 | 0/3 |

All six barrier failures occur at transfer above place. Missing stages remain
missing; failed paths do not receive zero quality cost. No-obstacle clearance
is unavailable, not infinite safety. See [all attempts](trial_measurements.csv),
[summary](capture/summary.json), [archive metadata](archive_manifest.json), and
[source bindings](source_bindings.json).

Fifteen matched reached pipeline calls show **16.2005% median reduction in
state-cost callback count**. This is not time speedup, independent per-edge
accuracy, algorithm-quality improvement or general reliability: sampled search
trees differ and both modes retain the original 3-second stage budget.

Adaptive calls evaluated 430,569 edges and 20,687,913 density samples; 1,957 edges
were rejected. The maximum accepted embedded error estimate was
0.000999999444148698, with compiled Boost 1.83.0 (`108300`). Embedded error is not
a true-error certificate; the narrow-peak limitation test remains explicit.
The captured common 0.01-rad trajectory cost is not a reference-agreement test
of each online edge integral. Numerical accuracy remains **unverified**.

Collision resolution, obstacles, dense path audit, starts/goals, seeds, source,
Release objects/binaries and dependencies match the [predeclared protocol](../../../docs/protocols/conditioning_integration_v1.json).
Cache and single-copy optimizations stay off. Adaptive integration stays
default-off. No new release tag, remote upload, historical timing comparison,
pooled cohort or stable-gate closure is justified by these results. Missing
original-OMPL search-log coverage in the previous range study remains unresolved.

Before capture, 1,127 Python and 77 C++ cases plus seven CTest wrappers passed;
the seven wrappers are not additional unique cases. Reproduction commands and
remaining gates are in [implementation notes](../../../docs/adaptive_conditioning_cost.md).

Final archive regression: 1,146 Python cases passed in 49.56 seconds; with
77 unchanged-runtime C++ cases this is 1,223 distinct cases plus seven CTest
wrappers (1,230 checks). All 15 existing release records/tags verified. See
[packaging checks](packaging_checks.json); this is not clean-environment validation.

Verify without rewriting evidence, from a sourced Ubuntu/Jazzy repository root:

```bash
python3 scripts/archive_conditioning_integration.py \
  --study artifacts/baselines/m2_conditioning_integration_v1_20261003/capture --verify-only
```

Next: independently compare returned-edge integrals with a fine reference before
any accuracy claim, then complete the controlled full-task/controller/physics
work. Reduced callback counts alone are not a reason to enable this by default.
