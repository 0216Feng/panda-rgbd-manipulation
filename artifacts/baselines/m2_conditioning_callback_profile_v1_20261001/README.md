[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Callback Profile V1

Runtime `0eb612e70fe9807fca16ac129fb2009ee8f9de43`;
[frozen protocol](../../../docs/protocols/conditioning_callback_profile_v1.md).
Six isolated RRTstar baseline-free attempts, three matched seeds, unchanged
3 s stage budgets. All six evidence contracts pass; **control 3/3 plans, custom
1/3 plans**, with both custom failures at return to start. No retry or fallback.
This instrumented study is not pooled with the prior 90-trial ablation.

| All attempts per mode | Cost-disabled control | Custom objective |
|---|---:|---:|
| Typed pipeline calls | 9 | 9 |
| Metric evaluations | 1,069,461 | 1,420,919 |
| Objective evaluations | 0 | 1,356,390 |
| Conditioning-validity evaluations | 1,069,461 | 64,529 |
| Metric elapsed sum (s) | 21.4010 | 27.5466 |
| Objective elapsed sum (s) | 0 | 26.3669 |
| Conditioning-validity elapsed sum (s) | 21.4855 | 1.3039 |
| Context solve wall-time sum (s) | 27.1455 | 28.1350 |
| Independent audit wall-time sum (s) | 0.0264 | 0.0197 |
| Median per-call mean metric duration (us) | 20.0022 | 19.2920 |

Metric time includes state copying/conversion/update, Jacobian and SVD, not
isolated SVD. Nested metric/validity/objective times cannot be added; threaded
sums are not CPU utilization and can exceed wall time. Goal sampling is joined
before snapshots; independent audit metric work is excluded from search counts.
Timing instrumentation changes overhead; do not infer causal certainty or
general improvement from one fixture and three seeds.

The observations support investigating redundant exact-state evaluations:
custom metric work is substantial (27.55 s summed versus 28.14 s solve wall).
They do not establish cache hit rate or show that a cache will improve success.
Keep default upstream planning. Next test a request-local, bounded exact-state
cache against uncached computation with concurrency/parity/rejection checks,
then a separately predeclared matched cohort. No quantization or collision/audit
bypass, no retroactive budgets, and preserve these two failed attempts.

[Per-call CSV](callback_measurements.csv), all native profiles,
summary, source/dependency/model manifest,
[171 Git bindings](source_bindings.json), archive/original hashes
and all logs retained. Archive verification recomputes callback measurements and
summary from original reports and requires matching source/install/model/paired
inputs plus launch termination. [Software checks](../../../docs/protocols/conditioning_callback_profile_v1-software.json)
pass 911 pytest + 48 Google Test cases + six wrappers (959 distinct, 965 checks).
Known synthetic unit logger/geometry notices are disclosed separately from
native health. No physical, clean-environment or stable acceptance claim.

[Packaging checks](packaging_checks.json) add explicit typed-mode mismatch rejection:
913 pytest + 48 Google Test + six wrappers pass (961 distinct, 967 checks).
All six original captures revalidate after this check; their runtime/pre-execution
counts remain unchanged. No native cohort is rerun or relabeled.

To archive another complete capture without overwriting earlier evidence:

```bash
python3 scripts/archive_conditioning_profile.py \
  --study artifacts/runs/conditioning_callback_profile_v1_20261001 \
  --output artifacts/baselines/conditioning_profile_new
```
