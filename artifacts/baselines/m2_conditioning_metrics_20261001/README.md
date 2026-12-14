[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Shared Conditioning Measurements

Development evidence only. This checks measurement integration, not physical
execution, statistical ablation, improved planning or stable v1.1.0 acceptance.
Runtime source is `41dc4817d427e8ba62981a673e0ef5a4bbc1723c`.

## Frozen Checks

Three independent RRTstar processes use seed 42, the same Panda collision model
and meshes, fixed start/pre-grasp/transfer/home joint goals, no world obstacle,
one second per stage and eight seconds whole-task budget. Range zero preserves
the original configuration. Installed binary/interface hashes match.
69 file-to-Git bindings verify the runtime source.

All three complete the three-stage planning task and common measurements.
Upstream uses the original OMPL plugin; control keeps the audited wrapper but
disables its custom cost; objective enables the cost in the actual OMPL search.

| Mode | Joint L2 length (rad) | Diagnostic integral | Squared acceleration integral (rad²/s³) | Pipeline call total (s) |
| --- | ---: | ---: | ---: | ---: |
| Upstream | 2.446483 | 4.228805 | 40.068723 | 3.006773 |
| Control | 2.446546 | 4.228929 | 40.071245 | 3.063831 |
| Objective | 2.446892 | 4.229594 | 40.077816 | 3.219651 |

The custom objective records 49,998 / 47,905 / 51,249 cost evaluations across
the stages. Control records zero. Counts include native simplification before
external auditing. Nearly identical paths and the slightly higher objective
diagnostic integral **do not demonstrate improvement**. One seed and one fixture
per mode cannot establish a statistical performance or reliability claim.
Time budgets terminate by wall time, so explicit seeds alone do not imply bitwise
identical trajectories or identical random draws between modes.

Common metrics use the translational Jacobian at `panda_link8`, a 0.01 joint
interpolation step, and at most 50,000 samples per stage. Collision, continuity
and joint bounds remain mandatory. No-world-obstacle runs have no meaningful
world-clearance minimum. L2 length differs from the pre-existing L1 field.
Pipeline times include adapters, retiming and plugin audit, not pure solver time.
Trajectory duration/smoothness are planned, not measured controller execution.

## Retained Exploration

Five dirty-source checks remain separate: one successful original-plugin single
goal measurement and four failed obstacle transfer checks. The latter comprise
objective and upstream at three seconds per stage, upstream at ten seconds, and
upstream at five seconds with range 0.4. All failed at `transfer above place`.
Increasing the budget or setting range did not repair this fixture.

The first two logs also incorrectly label the task's deliberate exit code 1 as
a native lifecycle error. Their original reports are preserved. The repaired
classifier distinguishes reported planning failure from process crashes; it
does not convert failed planning into success. Other exits/signals/exceptions
remain faults. Dirty checks are not pooled with frozen comparative evidence.

## Evidence And Remaining Work

- Canonical outcomes and metrics, CSV.
- [Verified source bindings](source_bindings.json), software checks.
- Per-attempt logs, source/installed/dependency manifests and model inputs are retained.
- Original file hashes precede path redaction, JSON formatting and whitespace normalization.
- CSV reason cells strip line-ending whitespace only; canonical JSON reasons remain unchanged.

Software checks pass: 806 pytest cases and 45 Google Test cases; all six CTest
wrappers pass. Wrappers are not counted again in the 851 distinct cases.
Release ledgers/tags are unchanged; no remote publication or stable promotion.

Next: diagnose the failed obstacle transfer on original and custom modes, freeze
a diverse paired task/seed matrix and numeric gates, then retain every success
and failure in formal ablation. Controlled Python/MTC and fresh-world physical
acceptance remain separate open v1.1.0 requirements.
