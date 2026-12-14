[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](adaptive_conditioning_cost.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](adaptive_conditioning_cost.zh-CN.md)

# Bounded Adaptive Conditioning Cost

Development implementation, 2026-10-03. **Release build and unit regression
passed in WSL; paired native diagnosis finds no barrier-success improvement.
Numerical accuracy remains unverified.**
The previous [range diagnosis](../artifacts/baselines/m2_conditioning_barrier_range_v1_20261003/README.md)
did not improve custom-objective barrier success. This change tests a different
engineering hypothesis: reduce expensive Jacobian/SVD samples in each search
edge without changing collision checking or the returned-path safety audit.
It does not establish the sole cause of those failures.

## Implementation And Limits

The default remains OMPL `StateCostIntegralObjective` with its original motion
cost. Opt-in `conditioning_adaptive_cost:=true` overrides only the edge integral
using [Boost's Gauss-Kronrod routine](https://www.boost.org/doc/libs/1_83_0/libs/math/doc/html/math_toolkit/gauss_kronrod.html):
15 points, relative embedded-rule error estimate tolerance `0.001`, recursion
depth at most 3. Both endpoints are also evaluated. The binary-tree work limit
is **227 density evaluations per edge**. A zero-length edge still checks both
endpoints before returning zero cost.

The integrand is the existing translational-Jacobian and joint-limit density,
parameterized along the original joint-space interpolation. Cost is multiplied
by the original state-space edge distance. Nonfinite density, density below one,
invalid/overflowing length, exhausted work or a reported error above tolerance
returns infinite edge cost, never a small replacement cost. Cache and single-copy
optimizations must be off; adaptive cost requires the objective to be enabled.
Only bounded one-DOF joint spaces are supported.

**An embedded-rule error estimate is not a certified mathematical error bound.**
The C++ tests deliberately include a narrow-peak counterexample that passes
the estimated error test while its true integral differs by more than tolerance.
Therefore the method does not certify singularity avoidance, collision freedom
or continuous-time safety, and is not enabled by default.

Collision segment fraction stays `0.001`. Original bounds/path constraints and
collision validity remain delegated to MoveIt. Returned-path auditing stays
at <=0.02 rad subdivisions; common task-quality measurements stay at 0.01 rad.
These are still discretized audits, not continuous collision certificates. The
common fine-sample cost must be used to compare algorithm quality, not the new
online integral alone. No budgets, goals, obstacles, clearance thresholds,
approximate-solution rules or default planner configuration are relaxed.

## Diagnostic Evidence

Current typed reports add integration schema 1, compiled `BOOST_VERSION`, mode,
edge/sample/rejection counters and maximum accepted relative error estimate.
The collector requires mode readback, bounded counts, state-cost callback
coverage and no mixed optimization modes. Old archived reports do not acquire
this new evidence retroactively. These counts are not collision samples;
callback timings cover density evaluations, not all numerical-integrator work.

The C++ test source covers analytic integrals, edge reversal, zero length,
endpoints/interior, NaN/Inf/under-one inputs, exceptions, overflow, unresolved
error, the estimator limitation and 1,000 concurrent independent evaluations.
All 10 new native tests passed, together with the 67 existing C++ tests. The
seven CTest wrappers also passed; they are not seven additional unique cases.
The final ROS/Jazzy Python suite, including the study-runner tests, passed 1,127
tests in 49.75 seconds. This is 1,204 distinct Python/C++ cases, plus seven CTest
wrappers (1,211 checks). All 15 existing release records/tags also verified.
These results establish software regression only.

The initial Windows Python run has four existing POSIX-process-fixture failures
because `os.killpg/getpgid` do not exist on Windows. It is not a Linux regression
result. WSL access was subsequently restored through approved execution and the
native regression above passed. The subsequent [twelve-attempt native diagnosis](../artifacts/baselines/m2_conditioning_integration_v1_20261003/README.md)
verified 357 source bindings and 30 typed reports: both modes passed free tasks
3/3 and failed barrier transfers 3/3. Matched reached calls reduced state-cost
callback count by a median 16.2005%, not demonstrated time or quality improvement.
All failed attempts are retained; no candidate tag or default change follows.

The new [twelve-cell protocol](protocols/conditioning_integration_v1.json) pairs
legacy/adaptive integration on free and previously failing barrier tasks with
seeds 42/71/103, original 3-second stage budgets, unchanged collision checks and
cache/single-copy disabled. The runner records all failures and checks source,
Release objects/binaries, model, dependencies, mode and typed counters. It is a
development search-work diagnosis with no candidate pass target. Common task
cost at 0.01 rad is not an independent numerical-agreement test of each edge.

## Required Validation Before A Candidate

Run from the repository root inside Ubuntu:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation_cpp panda_manipulation \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon test --packages-select panda_manipulation_cpp
colcon test-result --test-result-base build/panda_manipulation_cpp --all
python3 -m pytest -q src/panda_manipulation/test
# After committing the complete source/protocol and with a new output directory:
python3 scripts/run_conditioning_integration.py \
  --output artifacts/runs/conditioning_integration_v1_20261003
```

Freeze the paired protocol and compiler/object/binary/model/dependency
fingerprints before capture. Preserve
every failed attempt, sampling rejection and approximate solution. Include
previously failing barriers, measured clearance and common-cost accuracy; verify
original OMPL logging separately before depending on its search statistics.
No positive performance or quality result, physical execution, full-task
integration, clean-environment reproduction or stable v1.1.0 gate is claimed.
