[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](random_regression_runner.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](random_regression_runner.zh-CN.md)

# Frozen Random Corpus and Task Runner

Pose-profile qualification failure:
source 23aa4d5 retains three passing sources, one passing native task, one Python
node failure and four UNRUN tasks. No formal cohort started. Repair 9d2df11 passes
software only; use new inputs and a complete new qualification, not resumed positions.

October 20 cohort, audited October 24:
source 1819e62 passes independent replay of its three-source/six-task qualification.
The formal batch stops during acquisition with 25 recorded sources, one retained
RUNNING row and four UNRUN; all sixty tasks remain UNRUN and no corpus is frozen.
The old session/process is absent, and all 25 recorded source verdicts replay
unchanged. Preserve this incomplete batch and use a new complete cohort next.

Precision-repaired candidate verification
passes full software, thirty exact-input checks, 180 adjacent-double rejections
and one fresh physical diagnostic at the failed setup. The original cohort is
not resumed; new same-source qualification and a full new cohort are still required.

First source-bound run:
source 1370128 passes qualification and all thirty formal sources, then halts
after 7 successful tasks and one native pre-motion failure. Fifty-two stay UNRUN.
Offline replay identifies a default-JSON-parser one-ULP rejection on the captured
input; exact parsing requires a new candidate, not old-result regrading.

The [random-only machine protocol](random_regression_v1.json) preserves the
parent v1/v2 random seed, scene order, all physical/numeric limits and thresholds:
thirty tasks per backend, at least 27/30, and at least 9/10 in each Y stratum.
Any unexplained controller failure or unverified integrity prevents a passing
completed cohort. Original fixed protocol IDs, inputs, readiness flags and
historical verdicts remain unchanged. Inherited fixed IDs are reference metadata,
not random inputs; the new per-scene corpus is authoritative for this runner.

There is no arbitrary trial-count override or resume. Default mode is `cohort`:
thirty visual acquisitions and sixty paired fresh-world tasks. Default action is
plan-only, which writes every position UNRUN and dispatches no ROS process.

```bash
python3 scripts/run_random_regression.py --output-dir artifacts/runs/random_plan
```

## Same-Source Qualification

Before execution, qualify the first declared negative/center/positive-Y units
on one clean commit and frozen runtime. This separate mode has three fresh
visual acquisitions and six complete tasks. It cannot award the formal random
gate. Old-source results, diagnostic inputs and a green summary alone are not
qualification: the runner replays all source/task files and original verdicts.

```bash
python3 scripts/run_random_regression.py --mode qualification --execute \
  --output-dir artifacts/runs/random_qualification
python3 scripts/run_random_regression.py --execute \
  --qualification-dir artifacts/runs/random_qualification \
  --output-dir artifacts/runs/random_cohort
```

Keep the **same clean commit** between both commands. Do not commit documentation
or change runtime during qualification/corpus/task execution. A new output is
mandatory; prior positions cannot be overwritten or resumed. Source identity,
installed execution files, SDK/project sensor, compiler profiles, dependency
versions and plan bytes are rechecked. The runtime reference-world hash is only
a base-runtime reference; every actual scene has its own derived-world identity.

## Full-Pose Calibration Profile

The separate `full_pose_settled_v3` profile adds the opt-in
[held-payload settling admission](payload_settling.md) on both backends.
Its [own manifest](random_regression_settled_v3.json) retains all original
physical limits/counts and preserves the v1/v2 manifest bytes. It requires its
own new same-source qualification; v2 results cannot authorize it.

The default remains `translation_v1` and the historical machine manifest is
unchanged. Select `--execution-profile full_pose_v2` explicitly for the native
and Python full-pose calibration policies. Its separate
[machine manifest](random_regression_pose_v2.json) binds the policies and shared
dual-link measured FK requirement without changing scene order, denominators,
physical limits, computation allowance or deadlines. The plan, corpus protocol
ID, task commands, requested/effective policy readback and qualification replay
all bind this profile. A translation-profile qualification cannot authorize a
pose-profile cohort, or vice versa. Historical outcomes remain unchanged.

```bash
python3 scripts/run_random_regression.py --mode qualification --execute \
  --execution-profile full_pose_v2 \
  --output-dir artifacts/runs/pose_qualification
python3 scripts/run_random_regression.py --execute \
  --execution-profile full_pose_v2 \
  --qualification-dir artifacts/runs/pose_qualification \
  --output-dir artifacts/runs/pose_random_cohort
```

Use a new clean source and new directories for both steps. The second command
replays all six qualification tasks before dispatch; it must not be started
using the separate Python/native single-capture development results. Full-pose
measurements retain simulator-assisted rotation changes and an initial visual
upright prior, not unknown-orientation visual 6D estimation. All existing
planning/recovery differences remain, so this is not a framework ranking.

## Acquire, Freeze, Execute

Each CLI run has a fresh UUID identity in its plan. The collector validates
`--acquisition-plan-file` and binds plan ID, run ID, mode, source commit and scene
into configuration, result and the hashed snapshot body. The reader checks all
three copies. Qualification and cohort inputs, or inputs from another run, cannot
be moved between declared plans unnoticed. Legacy/default acquisitions omit this
optional binding and keep their prior behavior; they cannot qualify this runner.

All thirty source positions run in their original order before any cohort task.
Each uses the normal action-free RGB-D collector, the declared setup recipe and
explicit serialized/absolute sensor binding. Ten original observations, source
commit, exact world, snapshot, actual owned untraced SDK map, exception policy,
no task activity and strict Stop/owned cleanup must pass. A failed source retains
its original error/trace and stops the remaining source positions; all sixty
task positions remain UNRUN. No failed world is dropped or replaced.

Only complete source success creates `corpus.json`. Its content identity binds
the plan, source/runtime, scene order, exact visual snapshot IDs, contexts and
eight source evidence-file hashes per scene. Both task backends use the same
scene snapshot. Qualification inputs are not reused in the cohort. Before and
after every task, corpus bytes and all frozen source files/contexts are verified.
Missing/changed evidence stops remaining tasks; it never falls back to truth poses.

The existing complete task collectors retain shared hand/contact/geometry,
admission, timing/recovery/numeric policies, 40 s cumulative computation, 240 s
outer task bounds, finite command-world distance and independent lift/placement/
tilt/home evidence. Source acquisition remains 120 s. A clean terminal planning
or physical failure remains recorded and may precede the next declared task.
Unexplained controller failure remains failure even if the producer says SUCCESS;
missing integrity halts later dispatch. No extra retries or tolerance changes.

## Reporting Boundary

`journal.json`, `summary.json`, `attempts.csv` and `report.md` retain all declared
positions. Summaries include each backend/stratum, successful/failed/UNRUN counts,
Wilson intervals over recorded attempts and finite metrics from failed attempts
as well as successful ones, with valid n. Qualification uses `DEVELOPMENT_PASS`,
never the formal `PASS` gate. Source acquisitions are not physical tasks.

Individual source/task contexts validate only one capture and never award a
cohort gate. The complete random aggregator applies the original requirements
separately. Native execution remains the existing controller adapter, not MTC
`Task.execute()`; search/IK/stage/transaction/recovery differences prohibit a
framework ranking. Inputs retain an upright prior and existing truth-assisted
payload/recovery/calibration/scoring; this is not vision-only control or hardware
validation. SDK maps and command clearances retain their documented finite scope.

Implementation/offline tests alone do not pass this cohort. The source-bound
qualification, all thirty acquisitions and all sixty task positions still need
their own actual evidence. Obstacle/cancel, OMPL contribution/ablation, clean
reproduction and final-release acceptance remain independent OPEN gates. The old
errno 61 cause/repair is not inferred from subsequent successes.
