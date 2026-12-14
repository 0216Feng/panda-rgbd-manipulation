[English](prospective_scene_suites.md) | [简体中文](prospective_scene_suites.zh-CN.md)

# Resumable Fixed And Obstacle Suites

`scripts/run_prospective_scene_suite.py` declares new, source-bound simulation suites.
It does not extend or rewrite the completed recovered random cohort. Each attempt
starts a fresh world; resume occurs between tasks, not inside a robot trajectory.
The protocol is `prospective_fixed_obstacle_source_v1`, with append-only orchestration
`prospective_fixed_obstacle_session_v1`. No ROS processes start without `--execute`.

## Declared Matrix

| Family | Independent qualification | Subsequent complete cohort | Numeric requirement |
| --- | --- | --- | --- |
| `fixed` | 1 fresh RGB-D source, 2 paired tasks | 10 new sources, 20 tasks | At least 9/10 successes per backend |
| `obstacle` | 3 fresh sources, 6 paired tasks, one scene per barrier family | 30 new sources, 60 tasks | At least 9/10 per barrier family per backend, hence at least 27/30 per backend |

Native and Python task order alternates using the original registered scene schedule.
Each source is action-free and purpose-bound to the exact plan, run, family, mode,
source commit and world. All sources must pass before the corpus freezes and before
any task starts. Qualification images cannot supply the subsequent cohort. Numeric
limits, collision checks, controller-failure rejection, cleanup requirements and
the SDK/sensor fingerprints are unchanged. The full-pose settled reset-v4 execution
profile is mandatory; a rebuilt library with a different fingerprint is not silently
accepted. The complete manifest is embedded in every immutable acquisition plan.

## Execute

Run in Ubuntu/WSL after loading ROS and the existing installed workspace. Commit
source changes first. The runner refuses a dirty or changed source/runtime identity.
The examples use new directories; choose new names for a new declaration.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_prospective_scene_suite.py \
  --family fixed --mode qualification --execute \
  --output-dir artifacts/runs/prospective_fixed_qualification
```

After qualification completes successfully, the cohort independently replays its
source and task evidence, binds its plan/event head, and acquires new inputs:

```bash
python3 scripts/run_prospective_scene_suite.py \
  --family fixed --mode cohort --execute \
  --qualification-dir artifacts/runs/prospective_fixed_qualification \
  --output-dir artifacts/runs/prospective_fixed_cohort
```

For obstacles, use `--family obstacle` and distinct qualification/cohort directories.
A qualification from another family, source commit, profile or runtime is refused.
Omit `--execute` to freeze a plan only; even a plan-only cohort requires a successfully
replayed qualification. A cohort plan is not evidence of completed physical tasks.

## Pause And Resume

Use a second terminal to request a boundary pause; the active attempt finishes,
is graded and cleaned up, then dispatch stops. Status queries do not start work:

```bash
python3 scripts/run_prospective_scene_suite.py \
  --output-dir artifacts/runs/prospective_fixed_cohort --pause --reason "user break"
python3 scripts/run_prospective_scene_suite.py \
  --output-dir artifacts/runs/prospective_fixed_cohort --status
python3 scripts/run_prospective_scene_suite.py \
  --output-dir artifacts/runs/prospective_fixed_cohort --resume --execute
```

`--pause-now` requests supervised cancellation, not a real-time emergency stop.
Completed successes and failures never rerun. One acknowledged interruption may
create a separate second attempt without overwriting the first; all attempts remain
visible. Hashes, frozen inputs, event chain, source/runtime and exclusive ownership
are rechecked. Unexpected dispatcher death requires explicit acknowledgement;
unproven cleanup, source/integrity faults or controller failures halt rather than
create replacement observations. See [shared pause rules](resumable_experiments.md).
Exit codes: 0 for a query/plan or fully passing suite, 75 for PAUSED, 1 for failure,
2 for refused admission. Do not treat a paused run as a passed prerequisite.

## Evidence And Limits

`status.json` is a rebuildable view; `events/`, attempt manifests, supervisor logs,
`acquisition_plan.json` and `corpus.json` retain the evidence. Both successes and
failures remain in fixed planned denominators. Qualification can yield only
`DEVELOPMENT_PASS_SCENE`. A complete cohort meeting the original numeric criteria
can yield `PASS_SCENE` and `prospective_suite_limits_met=true`. Original v1/v2 gates
and `stable_acceptance_completed` remain false; release acceptance requires a separate
review of all [v1.1 gates](releases/v1.1.0-acceptance.md).

These suites validate simulated physics using frozen RGB-D pose inputs and an
upright-box prior. Payload calibration/validation uses Gazebo truth. They do not
demonstrate real hardware, continuous live perception, arbitrary objects, unbiased
reliability after user interruptions, or a causal ranking of different task stacks.
Obstacle task success alone is not a continuous-collision proof; retain the existing
per-phase world-clearance, contact and physical placement/return-home evidence.
