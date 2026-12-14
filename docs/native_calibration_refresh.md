[English](native_calibration_refresh.md) | [简体中文](native_calibration_refresh.zh-CN.md)

# Unapplied Calibration Suffix Refresh

The opt-in development policy `native_unapplied_suffix_refresh_v1` is disabled by
default. Both MTC launch entries forward `native_calibration_refresh_policy`;
the collector exposes `--native-calibration-refresh-policy`. It requires full-pose
calibration, reset-v2 settling, original shared numeric/computation limits, finite
world clearance, owned execution, physical/home observations and strict shutdown.
Fault injection, cancellation probes and debugger modes cannot be combined in the
collector. Old fixed/goal qualification readers refuse this diagnostic policy.

## Runtime Boundary

The original default still aborts a changed calibration transaction. An explicit
refresh catches only the typed geometric rejection from `after_suffix_plan`, before
the live model is applied and before any replacement suffix command. One refresh
is allowed; a second drift fails. Stale/malformed samples, robot movement, service
failures, collisions, failed audits, exhausted budgets, controller errors and
`after_apply` failures are not generic retry cases.

The rejected task is destroyed on unwind. Before resampling, the runtime records
the old measurement, suffix metrics, motion names, geometry, sample count and
planning allowance; clears the discarded private model/task state; and retains the
original grasp reference and robot-position anchor. It then runs a new bounded
settling observation, acquires new pose/feedback/FK data and rebuilds/revalidates the
entire suffix. The original 40-second ledger continues across both attempts,
including settling; it is never restarted. Joint/finger anchor thresholds remain
0.001 rad / 0.0001 m. Pose stability remains 2 mm / 1 degree and freshness 150 ms.
The original per-window settling and whole-task deadlines remain unchanged.

## Readback

The terminal reports policy and refresh count. `native_calibration_refresh` in
`execution_events` binds the immediately preceding rejected observation, discarded
measurement/audits and original budget admission time. Independent readback checks
the exact pose deltas, source/robot invariance, new sample identity/freshness,
discarded audit/geometry/quality and budget continuity before scoping the accepted
transaction through the existing full measurement/suffix validator. Original data
is not edited or erased. Both settling transactions are independently replayed.
Default readers do not opt into this projection, even if the diagnostic succeeds.

A passing run with count 0 does **not** exercise refresh. Branch coverage requires
count 1, retained rejection, valid new observation/model/suffix, all normal physical
and shutdown checks, and independent replay. Software fixtures are not physical
observations; neither implementation nor a count-0 pass repairs the old HALTED
qualification. A fresh preregistered diagnostic must precede any new qualification
adoption. Existing failures/UNRUN positions and all stable gates remain separate.

The measurement still uses simulator pose deltas plus an initial orientation prior,
not visual six-dimensional estimation or hardware safety certification.

Use the [separately bounded physical diagnostic](native_refresh_diagnostic.md), not
the HALTED qualification, for first real branch validation.
