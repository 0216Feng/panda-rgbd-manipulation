[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Goal Diagnostics And Matched Stopping

Development planning evidence, not physical execution or stable acceptance.
Runtime source: `18393b135704dd5755b36f3b6ff751e6c26fb48b`.
Six clean-source checks verify 138 file-to-Git bindings. Five contracts pass:
four positive plans and one expected hard-constraint rejection. The remaining
positive obstacle task fails and is retained as a failure, not a negative control.

## Paired PRM Fixture

Three independent processes use seed 42, identical Panda collision geometry,
meshes, installed artifacts, fixed start/pre-grasp/transfer/home joint goals and
one barrier. Range and goal bias preserve native defaults. Each stage gets 3 s;
the whole task gets 14 s. No planner fallback or collision/obstacle relaxation.

The original plugin and cost-disabled wrapper explicitly use
`PathLengthOptimizationObjective`; the custom mode replaces it with the
conditioning objective. Both objectives have zero satisfaction thresholds.
This matters: without an explicit objective, non-star PRM's native default uses
an infinite cost threshold and can stop at the first feasible solution.
[OMPL PRM implementation](https://github.com/ompl/ompl/blob/1.7.0/src/ompl/geometric/planners/prm/src/PRM.cpp),
[MoveIt objective configuration](https://github.com/moveit/moveit2/blob/2.12.4/moveit_planners/ompl/ompl_interface/src/model_based_planning_context.cpp).
The separate default-stopping exploration is not pooled with this comparison.

| Mode | Outcome | Joint L2 length (rad) | Diagnostic integral | Minimum world clearance (m) | Pipeline call total (s) |
| --- | --- | ---: | ---: | ---: | ---: |
| Original plugin | PASS | 3.771570 | 6.725575 | 0.002319 | 9.039157 |
| Wrapper, cost disabled | PASS | 5.398511 | 9.506986 | 0.002238 | 9.162208 |
| Custom objective | PASS | 3.427438 | 5.875229 | 0.003605 | 9.405885 |

All stages return exact solutions. Custom search/simplification records
80,016 / 102,603 / 81,904 cost evaluations; the wrapper control records zero.
The lower custom diagnostic integral in this single fixture is **not evidence
of general performance improvement**. PRM is multithreaded and budgets use wall
time; equal seeds do not guarantee equal random draws or identical trajectories.
Differences between original and wrapper are retained, not subtracted away.
Pipeline timings include adapters, retiming and audit, not pure solver time.
These small clearances are diagnostic values, not a formal safety margin gate.

## Exact Versus Approximate Solutions

Typed reports now carry solution availability, approximate status and goal
difference. A positive contract requires an available exact solution. OMPL's
goal difference is a state-space distance to the sampled goal, **not meters or
physical placement error**. Unavailable difference is -1; available difference
must be finite and nonnegative.
[OMPL ProblemDefinition](https://github.com/ompl/ompl/blob/1.7.0/src/ompl/base/ProblemDefinition.h).

The frozen RRTstar barrier control fails at transfer after 3 s per stage. Its
second-stage approximate difference is 3.070786299713329, rather than a tiny
numeric residual. A dirty-source original RRTConnect probe finds a route on
the same fixture. Thus this is a budget-limited RRTstar failure, not proof that
no path exists, a demonstrated custom-cost defect or a repaired RRTstar result.
The separate no-obstacle RRTstar objective check passes all three stages; it
does not replace the failed obstacle task. The hard-rejection check passes its
negative contract while its task state remains FAILED.

## Evidence And Limits

- [Canonical outcomes](summary.json), [CSV](measurements.csv), [source bindings](source_bindings.json).
- [Software validation](software_validation.json); per-attempt manifests, model inputs and logs.
- Six dirty-source explorations, including four failures, remain separate.
- Original hashes precede machine-root redaction, JSON formatting and log whitespace normalization.
- Derived CSV reason cells strip line-ending whitespace only; canonical reasons remain unchanged.

817 pytest and 45 Google Test cases pass: **862 distinct cases**. Six CTest
wrappers also pass, for 868 checks when wrappers are included. Testing uses the
existing WSL Ubuntu/Jazzy workspace and the documented narrow MoveIt 2.12.4
include-layout compatibility check; clean-environment reproduction is not proven.
No physical execution, statistical ablation, controlled Python/MTC comparison
or formal v1.1.0 gate is accepted here. Next: freeze diverse tasks/seeds and
numeric gates, run the paired matrix, and retain all failures and timeouts.
