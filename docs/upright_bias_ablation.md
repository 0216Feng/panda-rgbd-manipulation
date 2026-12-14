[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](upright_bias_ablation.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](upright_bias_ablation.zh-CN.md)

# Upright Cost-Bias Pilot Ablation

New opt-in policy: `upright_cost_bias_v1`; default `none` preserves original ranking.
All 24 shared poses and all original feasibility/preclose/contact/clearance/loaded
checks remain. For the frozen 0/20-degree palm families, tilted generators have
finite cost 1000, upright cost 0. Other families/malformed orientations fail closed.

Python subtracts that cost from the unchanged geometric score only after existing
eligibility filters. Original score, pose orientation, cost and adjusted ranking
are retained. MTC adds the cost to the pose generator's original zero cost using
the installed `CostTerm` API; IK/trajectory costs remain. Contact wrapper preserves
child cost. The selected solution is fully audited before control, including its
retained selected bias cost. Recovery task construction resets/reapplies the costs.

This is **finite preference**, not lexicographic priority or proof that the search
exhausted all upright complete tasks. MTC retains `task.plan(1)` and the original
120 s task planning bound. Tilted selection remains possible under finite costs
or bounded search and is reported without claiming that no upright task exists.
No planner, arm/hand scaling, controller waveform or safety threshold is changed.

## Frozen Pilot Matrix

After full regression and a clean commit, execute 12 serial fresh-world attempts:
two backends x two modes (`none`, `upright_cost_bias_v1`) x three repeats. Store new
attempts under `artifacts/runs/upright_bias_20261009/captures/`.

| Repeat | Python order | Native order |
| --- | --- | --- |
| 1 | none, bias | bias, none |
| 2 | bias, none | none, bias |
| 3 | none, bias | bias, none |

Use RRTConnect, shared admission/nominal geometry/hand/contact policies, measured
recovery, physical pose trace and receipt-aligned rotation telemetry. No injected
disturbance. Reuse historical snapshot
`afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519` and the same default
world bytes; no reacquisition/restamping. Overall bounds remain Python 300 s/native
240 s, with unchanged per-backend planning/retry/recovery budgets. Actual starts and
initial scenes must pass existing admission. Do not modify source/build during the
matrix. Keep every terminal failure and continue; missing result/task terminal or
unconfirmed owned cleanup stops the matrix, without restarting any attempt.

OMPL manipulation seeds are not explicitly frozen by the existing interface.
Alternating order and three repeats do not eliminate stochastic/physical variation.
This is a descriptive pilot within each backend, not a causal framework ranking.
Calibration and timing/search/recovery differences between backends remain disclosed.

## Metrics and Target

Report all 3 attempts per mode/backend, complete task/independent upright physics/
home/clean-exit/telemetry/readback success, failed stages/reasons, selected pitch,
original/biased costs, contact support, placement error and relative/world rotation.
Missing telemetry is missing, never zero; report valid counts beside every median.
Do not filter failures out of success denominators or merge historical cohorts.

Descriptive target per backend: bias has at least 2/3 complete successes and no
fewer than control; each mode has at least two valid rotation audits; biased median
bilateral elevated relative rotation is at most 5 degrees and at least 50% lower
than control. Not meeting it is a negative pilot, not a reason to regrade/retry or
change thresholds. Passing it does not establish reliability or stable acceptance.
Candidate-ranking ablation does not replace the separate required custom OMPL
objective/constraint and full-task quality experiments.

Software prerequisite: 2749 Python + 275 C++ = 3024 distinct passing cases. Focused
cases and 15 CTest wrappers are not extra. Formal v1.1.0/M2 gates remain OPEN.

## Executed Pilot

All 12 attempts are archived.
All complete captures pass. Python median relative rotation decreases 91.1%
(16.40 to 1.46 deg) and meets the frozen descriptive target. Native decreases 47.0%
(12.39 to 6.57 deg) but fails that target. Preserve the negative result and opt-in
default; this is not formal reliability, a global optimum or framework ranking.
