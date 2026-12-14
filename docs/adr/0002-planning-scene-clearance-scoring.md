[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](0002-planning-scene-clearance-scoring.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](0002-planning-scene-clearance-scoring.zh-CN.md)

# ADR 0002: PlanningScene Clearance Scoring

Status: accepted on 2026-09-13.

## Context

Collision validity is binary and does not distinguish a candidate that barely
clears the scene from one with useful margin. RViz trail overlap is also not a
reliable collision measurement. Grasp selection therefore needs a source-bound,
machine-readable clearance metric without giving a diagnostics component motion
execution authority.

## Decision

`trajectory_clearance_server` owns a MoveIt2 `PlanningSceneMonitor` and evaluates
every state in the combined pre-grasp OMPL and contact Cartesian trajectory. It
uses the active Allowed Collision Matrix and returns:

- signed minimum robot-to-world distance;
- trajectory point index at the minimum;
- nearest robot link and world object.

The service returns both the unfiltered scene minimum and a ranking distance
that excludes configured support objects (`table` by default) through a copied
Allowed Collision Matrix. The Python pipeline uses normalized obstacle clearance
only in the `full` score profile. `legacy` and `joint_margin` retain zero
clearance weight for reproducible ablation. A negative unfiltered signed distance
rejects the candidate. With clearance scoring enabled, service failure, missing
closest pairs or nonfinite values terminate the task explicitly; they cannot be
replaced by a zero score or routed into candidate recovery. Requests have a
bounded response timeout. Planning-only requests carry their virtual finger
positions instead of inheriting stationary Gazebo fingers.

The 2026-09-27 exact-SDF regression exposed a native FCL/libccd crash in a
distance query containing an infinite plane. The repair removes plane objects
only from a private distance snapshot and evaluates their two-sided clearance
against actual sphere, box and mesh geometry, including attached bodies and
link padding/scale. The monitored collision scene retains the original plane.
Mesh intersection is determined by triangles, not a world AABB. Conditional
plane permissions, mixed plane/solid objects and unsupported shapes fail
closed. This is not a replacement for MoveIt's collision validity checks.

## Consequences

Candidate decisions are explainable in final JSON and physical benchmark CSV,
while MoveIt2 remains responsible for planning and collision validity. The
service can rank or reject candidates but cannot plan, cancel, or execute motion.
The current query is robot-to-world only; self-collision validity remains with
MoveIt2's normal planning checks.

## Verification

The C++ service builds against ROS2 Jazzy/MoveIt2 and the focused software suite
passes. A local integration smoke retained an unfiltered `0.02775 m` table
clearance and measured four obstacle clearances from `0.0861 m` to `0.1407 m`;
the same fields reached validator JSON and CSV. A center-barrier smoke retained
two strict-feasible candidates and changed the rank-one yaw between `legacy` and
`full`, while exposing only `0.0026-0.0038 m` of obstacle margin. Both tasks later
failed outside candidate selection, so these are integration and ablation
evidence only, not physical reliability results.

The repair's live service probe measures a 10 mm-radius attached sphere at
world heights `-50/-5/+5/+50 mm` against the actual ground plane. It returns
`+40/-5/-5/+40 mm`, preserves scene geometry/ACM/attachments after cleanup,
rejects an unknown trajectory joint and remains responsive. Eight native
geometry tests and sixteen scoring-callback tests pass. The earlier crash
backtrace and all development attempts remain local for source-bound archiving;
full-chain planning and physical regressions are separate acceptance gates.
