[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Experiment Artifacts

## [v1.1.0](baselines/v1.1.0/README.md)

Released 15 December 2026. All seven simulation gates closed. Both workflows passed 140 pick-and-place tasks and 20 independent moving-stop checks in total. The planning ablation returned 65/90 successful plans and did not demonstrate an advantage for the custom cost.

Historical candidate records document development. They do not imply matching GitHub tags. Raw captures, host information, private logs and unpublished archives are excluded.

The early-failure collector archive
retains a failed source and unrun native diagnostic. Python 3678 pass; a new errno
61 traceback identifies active startup-log reading on the Windows mount. It does
not prove a storage repair or actual early-collection latency improvement.

The exact JSON decoding repair
passes 3639 Python and 336 C++ cases, thirty exact-input offline checks and
180 adjacent-double rejections. A fresh physical task at the failed setup
passes; old failed/UNRUN records remain unchanged and wider gates stay OPEN.

The incomplete random cohort
retains 30 valid sources, 7 task successes, one native pre-motion failure and
52 UNRUN positions. Offline captured-input replay proves a one-ULP default JSON
parse mismatch; diagnostics are not physical attempts. No old result is upgraded.

The source-exception provenance archive
keeps six action-free observations separate from three new qualification sources
and six passing physical tasks. All original failures remain; no errno 61
root cause/repair or formal random/stable gate is awarded. Python 3579 pass.

The changed-world adapter archive
retains two successful negative-Y tasks, the failed center-Y source and five
UNRUN positions. Three separate action-free diagnostics do not reproduce the
error or replace qualification. Broader random/stable gates stay OPEN.

The [sensor-input fixed cohort v2](baselines/sensor_fixed_v2_20261018/README.md)
records native 10/10 and Python 10/10 on source 475bda5, with two qualifications
excluded, no replacements and all 22 captures independently replayed. CSV,
physical-outcome figure, source/runtime identities and original failures remain
traceable. Only this source's fixed gate passes; wider/stable gates remain OPEN.

The [negative barrier-range diagnosis](baselines/m2_conditioning_barrier_range_v1_20261003/README.md)
retains all 18 attempts and 499 verified source bindings. Custom plans remain
0/3 at both ranges; six upstream search-statistics logs are missing. Native task
outcomes and the invalid dataset verdict remain separate. No release gate passes.

The [single-copy Release diagnosis](baselines/m2_conditioning_single_copy_v1_20261003/README.md)
retains 12 paired attempts, 342 source bindings, 30 typed reports and plots.
Median metric-duration reduction is 6.9059%, but each mode passes 3/6 task plans
and fails all barriers. This is timing evidence, not physics or stable acceptance.

Generated benchmark data is kept outside the project root so source files and
entry points remain easy to scan.

## Layout

- `baselines/`: curated benchmark reports referenced by the main README.
- `current/`: recent diagnostic runs that support active development.
- `runs/`: destination for new local experiments; ignored by Git.
- `archive/`: historical experiments grouped by topic; ignored by Git.
- `archive_manifest_20260829.csv`: original top-level name, new path, type,
  byte size, and modification time for every item moved during cleanup.

No historical experiment was deleted during the 2026-08-29 cleanup.

The final public release evidence is documented in
[`baselines/v1.0.0/README.md`](baselines/v1.0.0/README.md). It contains compact
reports and source/configuration fingerprints; raw logs and generated worlds
remain excluded from Git.

Planning-only M2 evidence is documented separately in
[`baselines/m2_grasp_candidate_planning_20260922/README.md`](baselines/m2_grasp_candidate_planning_20260922/README.md)
so planner-quality metrics cannot be mistaken for physical reliability.
The first explicit OMPL/Pilz/STOMP integration comparison is retained in
[`baselines/m2_planning_families_20260922/README.md`](baselines/m2_planning_families_20260922/README.md).

Native MTC static-world geometry and complete-task planning are recorded in
[`baselines/m2_mtc_gazebo_geometry_20260927/README.md`](baselines/m2_mtc_gazebo_geometry_20260927/README.md).
Its compact scrubbed logs and frozen SDF snapshots are deliberately retained
with model-resource fingerprints, including the expected unsafe-goal failure.
This exception does not expose raw machine paths or change v1.0 evidence.

The [shared Python/MTC geometry checkpoint](baselines/m2_shared_collision_scene_20260927/README.md)
retains live scene/model readbacks, current-source MTC plans, a separate default
Python physical regression and the earlier timeout. Its narrowly scoped,
path-scrubbed logs are retained to keep the failure diagnosis auditable.

The [virtual joint-state checkpoint](baselines/m2_virtual_joint_state_20260927/README.md)
separates 2/3 Python full plans (including the positive Y timeout), 3/3 native
MTC regressions, a live finger collision negative control and one independent
default physical regression. No framework latency or reliability comparison.

The [plane-clearance repair](baselines/m2_plane_clearance_20260927/README.md)
retains the native crash backtrace, actual two-sided distance controls,
source-separated cache failures, repaired 2/3 full plans and an independent
scored RGB-D physical regression. Positive Y remains failed; no reliability
improvement or MTC physical execution is claimed.

The [measured grasp-clearance checkpoint](baselines/m2_clearance_gate_20261001/README.md)
retains explicit TCP diagnostics, a 5 mm candidate gate, remeasured branch
history, exact-scene 3/3 full plans, an expected rejection and separate RGB-D
physics 1/1. Earlier TCP failures and immediate-pruning 2/3 remain source-bound;
curated sanitized logs/SDFs are retained. No whole-task margin certification.

## New Runs

The [exact-state cache diagnosis](baselines/m2_conditioning_cache_ablation_v1_20261002/README.md)
retains all twelve attempts, ten failed plans, 329 Git bindings and paired timing
plots. The optimization target fails; the cache stays default-off. This archive
is development evidence, not a new release or physical acceptance result.

The installed graph shutdown regression
records three clean six-node exits; it does not cover Gazebo cleanup.
The MTC measured-start checkpoint
records three full plans from actual Gazebo feedback, explicit feedback fault
rejections, and earlier probe failures. MTC controller execution is still pending.

Give each experiment its own directory instead of writing reports into the
project root:

```bash
mkdir -p artifacts/runs/my_experiment
python3 scripts/run_gazebo_physics_benchmark.py \
  --trials 1 \
  --csv artifacts/runs/my_experiment/results.csv \
  --markdown artifacts/runs/my_experiment/report.md \
  --svg artifacts/runs/my_experiment/chart.svg \
  --log-dir artifacts/runs/my_experiment/logs
```

Promote a result from `runs/` to `baselines/` only after its sample size,
configuration, success criteria, and failure accounting are documented.
