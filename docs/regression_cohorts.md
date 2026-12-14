[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](regression_cohorts.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](regression_cohorts.zh-CN.md)

# Frozen Regression Cohorts

The [frozen machine manifest](regression_cohorts_v1.json) is tested against its
source generator. Current readiness evidence
retains a Gazebo shutdown failure; no large cohort has started.

release_candidate_regression_v1 freezes counts, thresholds, inputs and order
before execution. Its generated JSON manifest and source generator must agree;
changing the design requires a new protocol identity. This is a candidate-source
prerequisite plan, not a declaration of complete stable acceptance.

| Family | Per Backend | Required | Order |
| --- | ---: | --- | --- |
| Fixed nominal | 10 | >=9/10 | Alternate native/Python first by repetition |
| Seeded random | 30 | >=27/30 and >=9/10 in each Y stratum | Ten negative/central/positive-Y scenes, interleaved pairs |
| Obstacles | 30 | >=9/10 per center/positive-Y/negative-Y family | Ten repetitions each, interleaved families/pairs |
| Moving-arm cancel | 10 | 10/10 verified cancel and independent stop | Alternate backend-first order |

Random seed 20261015 generates x in [.48,.56] m and Y strata [-.06,-.02],
[-.02,.02], [.02,.06], rounded to six decimals. This is not a seed claim for
OMPL or physics. Existing CHALLENGE_SCENARIOS supply exact obstacle geometry.
Changed worlds require action-free RGB-D snapshots before paired execution;
world generation/independent validation may use truth, never a planner pose shortcut.
Random/obstacle execution adapters are not yet qualified. The
[fixed batch runner](fixed_regression_runner.md) is implemented and tested offline,
but has not passed physical qualification; this manifest alone cannot pass a cohort.

Every normal trial requires complete task, independent lift >=.05 m, 3D place
error <=.05 m, final tilt <=15 degrees, unchanged post-terminal home gates,
complete finite command-world-clearance evidence, raw trace/rotation, original
40 s allowance, outer 240 s deadline, exact source/runtime identity and strict
Stop/owned cleanup. No unexplained native crash/controller failure is allowed in
an accepted cohort even if its success count reaches the rate threshold.

Known cancel trials retain task/physics FAILED and are never successful picks.
Require exact owned UUID/CANCELED, no following command, original failure and
unchanged independent stationarity gates. Planned denominators never shrink;
missing cases make the gate INCOMPLETE. Keep every failed attempt and all time
spent, no replacements or mid-cohort tuning. Missing terminal/Stop/cleanup or
runtime/source change halts the cohort. A terminal failure with confirmed cleanup
is retained and may precede the next declared case.

Use completion/planned counts, successful/failed metrics with valid-n values and
Wilson 95% intervals over observed attempts. Never infer broad reliability from
a small perfect batch or rank algorithms from disclosed framework-policy differences.
Declare source freeze and readiness qualification before each family. Final release
commit, larger geometry/fault coverage, custom OMPL ablation and clean reproduction
still require their original acceptance evidence; none is waived by this plan.
