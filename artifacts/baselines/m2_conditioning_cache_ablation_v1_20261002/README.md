[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Exact-State Cache Diagnosis V1

**Negative optimization result. Keep the cache disabled by default.**
Runtime source: `f858a0ee296a60a3003a551a8abf9637536f24c1`.
The [predeclared protocol](../../../docs/protocols/conditioning_cache_ablation_v1.md)
compares two tasks, three seeds and two capacities, in balanced alternating order.
RRTstar uses the custom objective in both modes. Collision checks, objective,
stage goals, 3 s stage budgets and 14 s task budgets are unchanged; no retries,
fallback, quantization or collision/audit caching. These are fixed joint-space
three-stage plans, not complete physical pick-and-place tasks.

## All-Attempt Results

| Measurement | Uncached (0) | Exact LRU (8192) |
|---|---:|---:|
| Attempts | 6 | 6 |
| Audited task plans | 1/6 | 1/6 |
| Free-space plans | 1/3 | 1/3 |
| Barrier plans | 0/3 | 0/3 |
| Barrier plans meeting 5 mm clearance | 0/3 | 0/3 |
| Typed pipeline reports | 15 | 15 |
| Metric invocations | 2,315,490 | 2,351,215 |
| Uncached computation attempts | 2,315,490 | 2,168,525 |
| Cache hits | 0 | 182,690 |
| Hit rate | 0% | 7.77% |
| Cache evictions | 0 | 2,045,645 |
| Sampled independent parity checks | 0 | 706 |
| Parity failures | 0 | 0 |

Both modes pass only the free-space seed-42 task. Free-space seeds 71 and 103
fail at return home (two failures per mode); all barrier seeds fail at transfer
(three failures per mode). **All ten failed attempts remain in the archive.**
The conditional Wilson 95% interval for each 1/6 plan rate is approximately
3.0-56.4%; six selected fixtures do not establish general reliability.

![All-attempt outcomes and cache hit rate](figures/outcomes.png)

There are **15/18 matched pipeline calls**, including failed tasks. Barrier
failures do not reach the final stage, so three paired calls are missing, not
zero-duration calls. The median relative reduction in mean metric-invocation
elapsed time is **-3.4112%** (negative means slower). The predeclared diagnostic
target requires all 18 pairs, at least 25% median reduction and no plan-success
loss. It fails both coverage and timing; plan-success loss is zero.

![Matched invocation timing, including failed tasks](figures/matched_timing.png)

Metric timing includes lookup, state conversion/update, Jacobian and SVD work;
parity recomputation is included in elapsed time but counted separately from
primary computations. Nested/threaded elapsed sums are not additive or CPU
utilization. Search samples can differ under wall-clock budgets; these pair
means are diagnostic observations, not an isolated SVD benchmark or a causal
performance estimate. Low hit rate and heavy eviction churn are consistent
with insufficient reuse, but the experiment does not isolate the cause.

## Evidence And Boundaries

- [All observations and failures](capture/measurements.json), [summary](capture/summary.json),
  [per-call CSV](callback_measurements.csv), and [source/model/dependency snapshot](capture/study_manifest.json).
- [329 Git bindings](source_bindings.json), [original capture hashes](archive_manifest.json),
  [figure hashes/provenance](figures/plot_manifest.json); every native and worker log is retained.
- The verifier recomputes observations and summary, checks source/install/model
  identities and paired fixtures, matches task payloads to native logs, and
  requires terminated launch ownership. No evidence or native lifecycle fault
  is present. Archive normalization only redacts machine roots, formats JSON
  and strips log trailing whitespace; numeric values/outcomes are unchanged.
- [Pre-execution software checks](../../../docs/protocols/conditioning_cache_ablation_v1-software.json):
  934 pytest + 61 Google Test cases + six wrappers (995 distinct, 1,001 checks).
  [Packaging checks](packaging_checks.json) pass 966 pytest + 61 Google Test cases
  + six wrappers (1,027 distinct, 1,033 checks). Payload unit fixtures do not
  require Docker-excluded logs; actual native logs are separately reverified
  by the archive CLI. This is not a fresh-container reproduction claim.

This cohort is separate from the earlier [90-attempt algorithm study](../m2_conditioning_ablation_v1_20261001/README.md)
and [six-attempt callback profile](../m2_conditioning_callback_profile_v1_20261001/README.md).
No pooling, general improvement, clean-environment, physical or stable-release
claim. The original algorithm-improvement and [v1.1.0 acceptance gates](../../../docs/releases/v1.1.0-acceptance.md)
remain open. This development archive does not create a new release tag.

## Next Decision

Do not tune this cohort retrospectively or enable the cache in normal demos.
Inspect repeated RobotState copies and dynamic Jacobian/SVD allocations next.
Prove semantic/numerical and concurrent-state isolation before choosing an
optimization, then freeze a new paired protocol with unchanged planner/safety
budgets and retain this negative baseline. Timing improvements alone cannot
close the full-task, controlled-framework or physical acceptance gates.

To independently reverify the retained capture in a sourced workspace:

```bash
python3 -c 'import sys; from pathlib import Path; sys.path.insert(0, "scripts"); from archive_conditioning_cache_ablation import verify; result = verify(Path("artifacts/baselines/m2_conditioning_cache_ablation_v1_20261002/capture")); print(len(result[3]), "Git bindings verified")'
```
