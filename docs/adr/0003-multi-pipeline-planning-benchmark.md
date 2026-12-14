[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](0003-multi-pipeline-planning-benchmark.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](0003-multi-pipeline-planning-benchmark.zh-CN.md)

# ADR 0003: Multi-Pipeline Planning Benchmark

Status: accepted on 2026-09-22; extended on 2026-09-23.

## Context

A MoveIt planner ID is meaningful only within its planning pipeline. Comparing
three OMPL planner configurations does not compare sampling, optimization, and
industrial motion-generation families. The project needs an explicit and
auditable pipeline selection without changing the validated execution default
or turning planning-only results into physical reliability claims.

Candidate prevalidation also removes the target object from the PlanningScene
while checking the final contact approach. A single removal diff can race with
MoveIt startup and incorrectly make the object block its own grasp.

## Decision

The Gazebo MoveIt launch loads three named pipelines while retaining `ompl` as
the default:

- `ompl` with `RRTConnectkConfigDefault` as the representative sampler;
- `pilz_industrial_motion_planner` with `PTP` as the industrial generator;
- `stomp` with `STOMP` as the trajectory optimizer.

Every `MotionPlanRequest` carries both `pipeline_id` and `planner_id`. The
planning-only runner exposes `--planning-family-suite`, uses the stable matrix
key `(pipeline, planner, scenario)`, validates that key when resuming, and
groups CSV/JSON/Markdown/SVG results by the same pair. The existing
`--planner-suite` remains the three-planner OMPL comparison.

For the expanded matrix, `--challenge-jitter-m` applies a seeded XY translation
to both target and obstacle. This preserves each canonical obstacle topology
while changing the arm workspace pose. Resume validation includes pipeline,
planner, scenario identity, and target coordinates.

Each trial starts a fresh Gazebo/MoveIt scene, checks global and Cartesian
candidate trajectories with collisions enabled, records all failures, and
stops before arm or gripper execution. While contact-approach validation is in
progress, the target manager periodically republishes the idempotent target
removal diff so PlanningScene synchronization cannot reintroduce the object.

The runner also exposes `--full-pipeline-plan-only`. This mode keeps arm and
gripper execution disabled, starts from the deterministic home state, and
continues through approach recovery, lift, pre-place planning, collision-checked
descent, retreat, and return-home planning. It carries forward each planned
trajectory endpoint instead of comparing virtual motion with unchanged Gazebo
joint feedback. The collision-checked descent trajectory produced during
pre-place validation is reused rather than solved again on a different IK
branch.

Reports distinguish strict prevalidation, validated bounded recovery,
downstream planning failure, recovery still required, and hard failure. A
strict candidate followed by a failed place plan therefore remains a strict
prevalidation success, but never becomes a full-pipeline success.

## Consequences

The project can now compare planning families without relying on display labels
or implicit defaults. The methods retain different semantics: Pilz PTP follows
deterministic point-to-point interpolation, STOMP optimizes a seed trajectory,
and OMPL samples the configuration space. Equal scenes and constraints make the
experiment controlled, but they do not make the algorithms interchangeable.

A failed family is retained in the denominator. Collision rejection and failure
to converge are valid measured outcomes, not infrastructure errors. These
planning-only trials do not verify controller execution, contact grasping, or
placement.

## Verification

The focused software suite passed `74/74`. In one obstacle-free fresh-world
matrix, all three representative configurations produced a strict-feasible
candidate set. In one `center_tall_barrier` matrix, OMPL/RRTConnect succeeded
with `3.7 mm` selected obstacle clearance. Pilz/PTP generated direct paths with
signed penetration from `-65.3 mm` to `-93.2 mm`; all were rejected. STOMP
loaded correctly but did not find a valid solution after 1001 iterations for
any of the four grasp yaws. No arm or gripper command was sent in either matrix.

The source-bound expanded matrix contains 90 trials: 37 strict passes, 46
bounded-recovery-required outcomes, and 7 hard failures. A separate full-pipeline
plan-only baseline completed candidate selection, approach, lift, pre-place,
descent, retreat, and return-home planning without sending controller or
gripper commands. The first center-barrier smoke exposed two additional system
issues: the negative-Y placement goal overlapped the parked auxiliary obstacle,
and planning could start before required collision objects reached MoveIt.
The runner now waits for `table` and `obstacle_block`, uses bounded branch
sampling, validates the exact pre-place descent, and uses the clear positive-Y
goal region for this planning-only challenge. The source-bound center-barrier
baseline then completed the strict full chain in 3/3 fresh worlds.

The next source-bound expansion covered center, positive-Y, and negative-Y
obstacle families. Center and negative-Y completed the strict full chain;
positive-Y failed closed during bounded approach recovery. All 12 positive-Y
branches stayed below the strict Cartesian contact threshold, with a maximum
fraction of `0.59375`. Recovery selection now excludes near-joint-limit
candidates when a safer branch exists and exactly aligns each tolerance-bounded
OMPL recovery endpoint before attempting final contact.

These are planning claims only. Physical execution evidence remains reported
separately, and MoveIt Task Constructor plus broader scenario and recovery
validation remain open M2 work.
