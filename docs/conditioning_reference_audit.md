[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioning_reference_audit.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](conditioning_reference_audit.zh-CN.md)

# Returned-Edge Reference Agreement

Development, 2026-10-03. **Release build, native regression and the complete
eighteen-attempt source-frozen planning capture passed evidence checks.** The previous
[twelve-attempt integration diagnosis](../artifacts/baselines/m2_conditioning_integration_v1_20261003/README.md)
did not improve barrier success. Reduced cost callbacks did not establish
numerical accuracy, so the new audit is opt-in and does not trigger a release tag.

The complete ROS/Jazzy regression passed 1,200 Python cases in 50.37 seconds
and 86 C++ cases. Eight CTest wrappers also passed, for 1,286 distinct cases
and 1,294 checks including wrappers. All 15 existing release records/tags
verified; these software checks alone do not establish sampled path agreement.

The [complete native archive](../artifacts/baselines/m2_conditioning_reference_v1_20261003/README.md)
retains 18 attempts, 48 typed reports and 537 verified Git file bindings.
Forty-two positive reference reports cover 2,620 returned edges with zero
reference-edge rejections. Maximum observed coarse/fine and adaptive/fine
relative differences are 4.11438e-6 and 1.72894e-6. The predeclared descriptive
coverage target passed; whole-task planning passed only 11/18, with seven
failures retained. This is not a task-success or stable-release target.

All six barrier RRTstar tasks still fail at transfer. Barrier PRM passes 3/3
with original integration and 2/3 with adaptive integration. The failed PRM
attempt has three passed reference reports but fails the downstream common
trajectory validation. Only one attempt per PRM mode meets the unchanged
5 mm clearance threshold. There is no demonstrated general quality or
reliability improvement. Defaults stay off; no new tag is warranted.

`conditioning_reference_audit:=true` independently reconstructs every positive
returned edge in actual OMPL states, using its original distance and interpolation.
It compares the adaptive integral with nested fixed trapezoid grids at maximum
coordinate steps **0.001/0.0005 rad**. It supports only bounded scalar revolute
variables. The old common L2 path cost stays separate; different distance-scaled
costs must not be compared as if they were the same quantity.

Each edge requires coarse/fine relative difference <=0.0001 and adaptive/fine
difference <=0.001. Relative errors use the positive fine-grid integral as
denominator. The audit reserves 227 worst-case adaptive evaluations per edge;
combined actual grid/adaptive work is <=50,000 density evaluations per context.
Nonfinite data, exhausted work, disagreement or lack of observed convergence
rejects the opt-in returned path. Original collision checks, 0.02-rad path audit,
0.01-rad common task measurements and 3-second stage search budget are unchanged.

The density/Jacobian kernel is shared; only the integration algorithms and
sample grids are independent. Reference work occurs after search, is excluded
from search callback counters and has its own elapsed-time field. Typed schema 1
records readback, performed/passed flags, edge and sample counts, failures,
partial sums, actual OMPL path length, maximum per-edge relative differences,
elapsed time and rejection reason. Partial/default zero sums are **not** failed
path-quality observations and cannot be used when the reference check did not pass.

**Agreement between two finite grids is not a mathematical true-error or
continuous-safety certificate.** Tests retain both a peak detected by the fixed
grid but missed by adaptive sampling, and a narrower peak missed by both grids.
Returned edges can already be subdivided; this capture does not independently
replay all wider search or rewiring edges. Agreement on the returned paths does
not establish online objective accuracy across the search tree.
Do not claim singularity avoidance, continuous collision freedom or real-robot
safety from this check. Cache/single-copy remain off; reference requires the
objective but can test returned paths from either online integration mode.

The [predeclared protocol](protocols/conditioning_reference_v1.json) keeps 18
attempts: three seeds, two online modes, free RRTstar, failing barrier RRTstar
and previously feasible barrier PRM. PRM adds returned obstacle-path coverage;
it does not discard RRTstar failures. The descriptive coverage target is >=30
positive reference reports, >=150 positive reference edges and zero reference
edge rejections. It is not a stable or physics target. Every failure, missing
stage, approximate solution and evidence fault must remain visible.

After Release build/native regression and committing the full source/protocol,
run in sourced Ubuntu/Jazzy with a new output:

```bash
python3 scripts/run_conditioning_reference.py \
  --output artifacts/runs/conditioning_reference_v1_20261003
```

Historical studies require their recorded source commit and a separate matching
build, not the current binary. Defaults remain off. No candidate, mathematical
accuracy, full-task, controlled framework comparison, physics, clean-environment
or stable v1.1.0 gate is established by this implementation or protocol alone.

Next work returns to controlled complete-task/controller/physics acceptance;
reference agreement must not substitute for those open gates. After a stable
release genuinely passes, freeze/link the next stable version's bilingual
acceptance plan before its formal cohort; this development study does not
trigger that handoff.
