[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](fixed_regression_runner.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](fixed_regression_runner.zh-CN.md)

# Frozen Fixed Runner

`scripts/run_fixed_regression.py` implements the fixed-center portion of the
[unchanged frozen protocol](regression_cohorts.md): ten native and ten Python
fresh worlds, alternating backend order. It calls the existing execution
collectors; motion, collision permissions, geometry, physical gates and budgets
are not changed. Random/obstacle/cancel adapters remain separate unfinished work.

The runner is implemented and tested offline, not physically qualified. The
earlier shutdown failure
is unresolved. Do not start a large cohort merely because a diagnostic run or a
unit test passes. Source-bound untraced qualification and shutdown investigation
must precede actual batch use; no formal release gate is awarded by this tool.

## Plan First

From a clean committed checkout, this command creates a plan and reports only.
It does not launch ROS or Gazebo:

```bash
python3 scripts/run_fixed_regression.py \
  --output-dir artifacts/runs/fixed_plan_preview
```

The default input is the committed historical RGB-D snapshot, with its original
source and guarded-input scope. It is not a new image acquisition or visual 6D
orientation estimate. Snapshot identity and exact world SHA must match the
frozen protocol. No trials, planner, budget, tolerance, debugger or replacement
override is exposed. Existing outputs cannot resume or be overwritten.

## Qualification

Actual execution additionally requires `--execute --readiness-native PATH
--readiness-python PATH`. These must be complete, untraced, same-commit normal
captures using the full shared profile. Missing, older, instrumented, failed or
incomplete evidence is rejected before any case is dispatched. This requirement
is necessary, not proof that the intermittent SDK fault is repaired.

The gate verifies source coverage and exact Git blob bytes, controlled input,
world, policy/numeric configuration, original producer verdict, independent
physical arithmetic and thresholds, raw post-terminal home, finite command-world
metrics, numeric/budget/action/hand readers, pose trace, rotation replay, sole
owned execution capability and strict Stop/owned cleanup. Shutdown health is
recomputed from the log, not accepted from a relabelled boolean.

Failed tasks can retain null terminal physical metrics. Arithmetic replay now
rejects unavailable/nonfinite maximum height, lift and placement scalars before
subtraction. It does not reconstruct missing metrics, alter the original verdict
or turn a failed task into a pass. Existing recorded failures remain unchanged.

Both collectors now bind owned capability build/install/plugin, official Gazebo
SDK and Python executable hashes before/after capture. The runner freezes these,
compiler/object/installed profiles and package versions, then compares the
qualification captures and every trial against them. Source/runtime/input/plan
changes, missing task terminal or unconfirmed cleanup halt remaining cases.
The existing collectors own the 240 s trial deadline and bounded cleanup; the
batch layer does not kill unrelated processes or replace their lifecycle logic.

## Retained Results

The plan, copied input, readiness, runtime identity, atomic journal/summary,
CSV/Markdown reports, per-case logs and complete capture folders are retained.
Every case begins UNRUN, then RUNNING, then RECORDED. A recorded attempt is not
necessarily a verified task terminal. Failures stay in their original slot;
remaining cases stay UNRUN after an integrity halt. No automatic restart.

Recorded attempts feed the original fixed gate, always planned 10/backend and
at least 9 successes with zero unexplained controller/cleanup failures. Missing
cases give INCOMPLETE. Prior structured controller failures cannot be hidden by
a later successful task. Summary metrics include all finite attempts, including
failures, each with valid n; Wilson intervals describe observed attempts only.
No pooled historical cohorts, framework ranking, real-hardware safety or complete
v1.1.0 acceptance claim. Current policies still differ in stage/search/transaction
scope; see the [policy inventory](execution_policy_inventory.md).

## Recorded Evidence

The offline checkpoint
retains 3310 final Python tests and three actual plan/refusal invocations with
zero fixed-cohort dispatch. Prior FAILED remains explicit. Physical qualification
and stable gates stay OPEN; synthetic unit dispatches are not physical trials.
