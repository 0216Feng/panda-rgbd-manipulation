[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioned_ompl.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioned_ompl.zh-CN.md)

# Conditioned OMPL (Development)

[Fixed-source smoke and retained failures](../artifacts/baselines/m2_conditioned_ompl_20261001/README.md)
verify integration, not performance improvement or formal acceptance.

This optional MoveIt PlannerManager uses the installed OMPLInterface, preserving
its collision and request-constraint checks. It adds a StateCostIntegralObjective
to the actual search, not just a score after planning. The existing launch default
is unchanged. This is a planning-only contribution under development, not a
stable release, hardware validation or a completed formal ablation.

## Objective And Constraints

For the tip's translational 3-by-N Jacobian, compute its smallest singular value
and condition number. Do not mix rotational and translational units. The cost
density is `1 + w_s * sigma_ref/(sigma_ref + sigma_min) + w_l * (1 - 2*margin)`,
where margin is the smallest joint distance to either bound divided by its range.
OMPL integrates this density along motions with state-space subdivision. Finite
weights in [0,100] bound the density; missing/nonfinite kinematics fails validity.
A rank-deficient Jacobian has a finite diagnostic ceiling of 1e12 and can be
rejected by explicit hard constraints. The default policy is a soft cost.

Use RRTstar for cost optimization. RRTConnect can satisfy validity checks but is
not converted into an optimizing algorithm by assigning a cost. This objective
is not a physical manipulability/force certificate, full-pose singularity measure
or Cartesian-stage guarantee. Continuous joints, non-chain groups and OMPL's
constrained state-space backend are currently unsupported and fail closed.

Successful responses are checked independently with at most 50,000 samples,
at most 0.02 rad between joint-interpolation samples and a 1.5 rad waypoint jump
ceiling. Collision, bounds, request constraints and enabled hard conditioning
limits must hold. `/conditioned_ompl_report` is a typed ROS message containing
conditioning, joint-jump, cost and rejection diagnostics. Discrete checks do not
prove continuous-time collision safety. Its cost is a diagnostic joint-space
integral, not necessarily the exact OMPL state-space cost.

## Reproduce The Development Smoke

After building and sourcing both packages:

```bash
python3 scripts/run_conditioned_ompl_smoke.py --mode upstream --output artifacts/runs/conditioning_upstream
python3 scripts/run_conditioned_ompl_smoke.py --mode control --output artifacts/runs/conditioning_control
python3 scripts/run_conditioned_ompl_smoke.py --mode objective --output artifacts/runs/conditioning_objective
python3 scripts/run_conditioned_ompl_smoke.py --mode reject --output artifacts/runs/conditioning_reject
```

Each command uses a fresh process, explicit OMPL seed (42 by default), isolated
ROS domain, unchanged single joint-space task and RRTstar configuration. Output
retains effective command, source hashes/dirty state, dependency versions, launch
log, task outcome and typed diagnostics. Rejection requires recorded rejected
states and a failed task, not a timeout or missing result. These small checks are
not a statistical performance comparison. A formal comparison must freeze
source, all model/configuration inputs, tasks, seeds, time budgets and samples,
and keep failures. Runtime changes remain opt-in via `conditioned_ompl:=true`;
`conditioning_objective:=false` is the same audited wrapper with original cost.
The explicit seed currently applies only to joint-space MTC smoke profiles.

## Common Measurements

The joint-space task measures all successful stage trajectories outside the
planner, including the **unmodified upstream plugin**. It uses the same
translational Jacobian at `panda_link8`, 0.01 joint interpolation step, bounded
50,000 samples per stage, L2 joint path length and trapezoidal density integral.
Collision/continuity/world-clearance validation remains separate and mandatory.
Incomplete task measurements are null, not zero or fabricated successes.
The older `joint_path_length_rad` field is L1; do not mix it with the new L2 field.

`planner_interface_wall_time_s` measures each MTC pipeline call including
adapters, retiming and plugin auditing, not pure OMPL solver time.
`planned_execution_duration_s` and integrated squared acceleration are computed
from the planned, time-parameterized trajectory, not physical execution or
controller tracking. Upstream/control comparisons include wrapper overhead;
control/objective comparisons retain the same wrapper validation policy.

An optional `--planning-budget-s` sets a per-stage budget; the whole-task limit
is the stage count times that budget plus five seconds. `--planner-range 0.4`
sets the selected original OMPL planner's extension range identically across
modes. Zero preserves its original configuration. Neither changes defaults or
establishes better performance. A paired test must match these settings, seed,
model hashes, joint goals, scene and evaluation criteria. For example:

```bash
python3 scripts/run_conditioned_ompl_smoke.py --mode upstream \
  --task-profile multistage --scene-profile barrier --planning-budget-s 5 \
  --planner-range 0.4 --timeout-s 45 --output artifacts/runs/upstream_barrier
```

A task's reported planning failure with intentional executable exit code 1 is
not classified as a native crash. It still fails the positive smoke contract.
Other process exits, signals, tracebacks and native exceptions remain faults.

## Goal And Stopping Diagnostics

Typed reports distinguish a solution from an **exact** solution. Approximate
paths remain failed; `solution_difference` is OMPL's state-space distance to its
sampled goal, not meters or physical placement error. Missing solutions use -1.
No missing/nonfinite value or approximate flag can pass a positive report.
These semantics follow the installed
[OMPL 1.7 ProblemDefinition API](https://github.com/ompl/ompl/blob/1.7.0/src/ompl/base/ProblemDefinition.h).

`--planner-log-level debug` enables opt-in native traces; it can perturb timings
and is not the default formal measurement setting. `--planner-goal-bias` accepts
[0,1]; -1 preserves the original setting. Failed exploration is kept, not replaced
by a tuned successful attempt.

PRM's original default uses an infinite cost threshold and stops at a feasible
path; an explicit custom objective normally has threshold zero. Equal allowed
seconds alone would not isolate the cost function. For paired cost studies,
`--planner-objective path_length` explicitly supplies the original path-length
objective to all modes before custom replacement. Both resulting objectives
then have zero threshold and continue within the allowed time. The default
keeps native behavior unchanged. This is a disclosed benchmark configuration,
not a modification to the upstream planner, RRTstar repair or guaranteed speedup.
See [OMPL 1.7 PRM](https://github.com/ompl/ompl/blob/1.7.0/src/ompl/geometric/planners/prm/src/PRM.cpp)
and [MoveIt 2.12.4 objective configuration](https://github.com/moveit/moveit2/blob/2.12.4/moveit_planners/ompl/ompl_interface/src/model_based_planning_context.cpp).

MoveIt 2.12.4 on this host exports a nonexistent OMPL include directory. A narrow
CMake compatibility branch replaces only that known path with the verified
installed header directory; it does not modify the system or hide other missing
dependencies. Review it when upgrading dependencies.
