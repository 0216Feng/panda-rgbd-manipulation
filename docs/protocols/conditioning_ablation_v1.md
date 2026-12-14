[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioning_ablation_v1.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioning_ablation_v1.zh-CN.md)

# Conditioning Ablation Protocol V1

Predeclared on 2026-10-01. [Machine-readable protocol](conditioning_ablation_v1.json).

Execution update: the complete frozen 90-cell study is now [archived with bilingual
analysis and figures](../../artifacts/baselines/m2_conditioning_ablation_v1_20261001/README.md).
64 audited plans; no evidence/native/worker-timeout faults. Descriptive improvement
targets failed. The protocol, thresholds and historical subset remain unchanged.
[Pre-execution software checks](conditioning_ablation_v1-software.json): 877 pytest
and 45 Google Test cases, plus six wrappers, pass; both ROS packages build.
Freeze source, protocol and installed artifacts before any full-matrix execution.
This is one algorithm study towards v1.1.0, not its complete acceptance, physical
manipulation or fixed-candidate full-task comparison. Prior development failures
stay separate and are not discarded or pooled into this cohort.

## Matrix And Controls

Five fixed joint tasks x two planners x three modes x three seeds = **90 trials**.
Tasks: baseline free/barrier, mirrored barrier, wide free/barrier. Baseline
preserves the previously difficult RRTstar transfer. Named joint vectors are
source-bound in `conditioning_fixtures.py`, with effective native vector readback.
All tasks plan pre-grasp-labelled joints, transfer joints and return to their
fixed start. These labels do not imply actual object grasping or gripper execution.

PRM and RRTstar are evaluated with original-plugin, cost-disabled wrapper and
actual-objective modes. RRTConnect is a separate feasibility preflight, not an
optimizing comparator. Seeds: 42, 71, 103. Rotate mode order in each matched block;
each mode starts ten blocks. Independent processes isolate planner state and ROS
domains. Wall-time stopping and multithreading prevent bitwise paired samples.

Each stage gets 3 s; the task gets 14 s. Native capture deadline is 40 s and worker
deadline 100 s. Range zero and goal bias -1 preserve native configuration;
info logging avoids debug overhead. Explicit path-length objectives have zero
optimization satisfaction threshold in original/control; the custom objective
replaces this with its zero-threshold conditioning integral. No hard policy is
enabled in this ablation; hard rejection already has independent controls.

## Outcomes And Gates

- Every planned attempt remains in its planner/mode/task denominator, including
  solver failures, missing reports, native crashes, timeouts and invalid evidence.
  No retries, alternate planner, changed obstacle or relaxed collision policy.
- Native positive contracts require all three ordered stages, collision/bounds/
  continuity audit, finite common metrics and effective fixture readback. Custom
  reports additionally require exact solutions and nonzero objective evaluations.
  Approximate RRTstar output remains failed planning.
- Barriers are built deterministically on a directly colliding interpolation,
  with at least 10 mm endpoint clearance. Actual full-path clearance must be
  finite and strictly positive for an audited plan. Independently report the
  **5 mm quality-margin gate**; a collision-free path below it does not pass that
  margin. Free-space tasks have no meaningful world-clearance gate (not zero).
- Bind source and protocol hashes, installed binaries/interfaces, dependency
  versions and collision URDF/meshes across the study. Within each matched block,
  also require identical start/goals, barrier and stage/waypoint diagnostics.
  Any evidence mismatch, native fault or timeout prevents a valid complete dataset.
- Complete means all 90 unique matrix cells exist. A `--limit` development run
  cannot pass completeness or any descriptive improvement target.

Primary descriptive comparison is the relative reduction of common diagnostic
cost against **both** references, only on matched successful pairs. Failures are
not assigned zero cost. Publish success-rate loss separately using all attempts.
Predeclared targets: at least 12 successful pairs per reference, at least three
task families and both planners, median reduction at least 5%, success-rate loss
at most 10 percentage points. These are descriptive sample targets, **not a
statistical significance test or evidence of general improvement**. Selection of
successful pairs is disclosed. Missing data or target failure yields no positive
improvement claim; numeric gates are not changed after observing results.

Also report Jacobian sigma/condition, joint margin, L2 length, planned squared
acceleration integral/duration, world clearance, pipeline wall times and failure
distribution per planner/mode/task. Pipeline timing includes adapters, retiming
and audit; planned duration is not measured physical execution.

Reporting supplement, 2026-10-01, before the full matrix: include per-group
95% Wilson score intervals, success-only sample standard deviations/counts and
capture references. A single observation has undefined sample deviation, not
zero. Intervals assume independent Bernoulli repeats of the same fixed task;
three seeds and wall-time variability do not establish industrial reliability or
population generalization. Formula: [NIST confidence intervals](https://www.itl.nist.gov/div898/handbook/prc/section2/prc241.htm).
The six-cell development capture remains in its original schema and is not
pooled or relabeled as a full cohort. No success or improvement gate changed.

## Run And Retain

From the committed, built Ubuntu/Jazzy workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_conditioning_ablation.py \
  --output artifacts/runs/conditioning_ablation_current --batch-size 3
python3 scripts/run_conditioning_ablation.py \
  --output artifacts/runs/conditioning_ablation_current --resume --batch-size 3
```

The runner freezes source, protocol, installed binaries and runtime before
trial 1. Batch size limits new slots in this invocation, not the 90-cell plan.
Explicit resume requires the same directory and runtime, checks immutable
start/terminal receipts and capture hashes, and refuses live owned workers.
An interrupted started slot with no terminal result is retained as an evidence
fault and never retried. CSV and JSON reports are rebuilt from receipts; Ctrl-C
requests a pause after the current worker. Historical pre-receipt studies remain
readable but cannot be resumed. Keep raw captures until the complete archive is
verified; publish bilingual analysis and plots with failures and known limits.
Dataset-valid exit status is not proof that improvement targets or stable release
gates passed. Controlled frameworks, physical regression and clean reproduction
remain separate requirements in the [v1.1.0 plan](../releases/v1.1.0-acceptance.md).
