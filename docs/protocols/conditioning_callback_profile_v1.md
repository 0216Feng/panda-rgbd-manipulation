[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioning_callback_profile_v1.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioning_callback_profile_v1.zh-CN.md)

# Callback Profiling V1

Predeclared on 2026-10-01; [machine protocol](conditioning_callback_profile_v1.json).
[Pre-execution checks](conditioning_callback_profile_v1-software.json): 911 pytest,
48 Google Test cases and six wrappers pass; both ROS packages build. These checks
do not prove the native diagnostic cohort ran.

Execution update: [all six attempts and 18 typed reports are archived](../../artifacts/baselines/m2_conditioning_callback_profile_v1_20261001/README.md).
Control plans 3/3; custom 1/3, two failed returns. No evidence fault; 171 bindings
verified. Packaging explicitly rechecks typed mode parity; prior observations
and pre-execution software counts remain unchanged.
This is an instrumented diagnosis following the negative
[90-trial study](../../artifacts/baselines/m2_conditioning_ablation_v1_20261001/README.md),
not an optimization claim. Preserve that cohort and its unchanged thresholds.

Six attempts: RRTstar, baseline free joint fixture, cost-disabled control versus
custom objective, seeds 42/71/103. Alternate mode order (control starts two blocks,
objective one). Stage budget 3 s, task 14 s, capture 40 s, worker 100 s; no retries,
fallback, obstacle change or physics. Freeze source and installed artifacts first.

Typed schema 1 reports completed callback counts and steady-clock elapsed sums:
metric conversion (RobotState copy/update + Jacobian + SVD), conditioning-validity
and objective callbacks, native context solve wall time, and independent audit
wall time. Goal sampling is joined before counter snapshots. Original collision
checks remain upstream; validity timing measures only the extra conditioning
check. Objective timing includes search/simplification; audit metrics are excluded
from search counters. Nested timing sums **must not be added**, and multithreaded
sums may exceed wall time. They are not CPU utilization or isolated SVD timing.
Instrumentation itself has overhead and this revision is not pooled with V1.

All six outcomes and every pipeline report remain, including approximate/failing
plans. Require source/model/install/input parity, finite nonnegative times,
integer counters, metric calls equal validity plus objective calls, no objective
activity when disabled, and one report per pipeline invocation. Any missing
report, worker/native fault or evidence mismatch invalidates the complete dataset.
Positive plan still requires the existing collision/continuity/exact-output audit.
Planning failure alone does not invalidate a diagnostic dataset.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_conditioning_profile.py \
  --output artifacts/runs/conditioning_callback_profile_v1
```

The runner refuses dirty source or existing output. Publish per-call and per-mode
counts/times plus all failures; low callback throughput suggests an optimization
direction, not proof of causality. Three seeds on one fixture cannot close stable
gates, demonstrate general improvement or replace controlled physical regression.
