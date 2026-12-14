[English](object_placement_goal.md) | [简体中文](object_placement_goal.zh-CN.md)

# Explicit Object Placement Goal

Both development collectors now accept `--placement-goal-xy X Y`. The object
center is in `panda_link0`; Z remains the existing 0.041 m upright-box convention.
This is not a palm pose. Omission keeps old defaults and launch arguments unchanged.
Use shared nominal geometry/candidates; the Python path additionally requires RGB-D.

Before a robot launch, the existing SDF collision importer binds the world and
mounting hashes. The object footprint must remain 5 mm inside the table and its
bottom within 2 mm above support. Axis-aligned box/plane intersection or touching
is refused, including the parked auxiliary obstacle. The original colliding goal
is not retried. Unsupported collision geometry is rejected by the existing importer.

The goal reaches both the planning node and the physical validator through their
existing launch parameters. The native terminal adds `place_goal_base_m`; the Python
shared-grasp contract retains `place_center`. Collectors check these actual goals
and independently recompute final 3D error against the SDF-derived settled endpoint. Missing
or mismatched data fail rather than allowing an old target to validate a new goal.

This optional endpoint contract does not change the registered fixed/obstacle
protocols. A future explicit-goal cohort needs its own frozen protocol and fresh
source-bound qualification. Do not append it to the HALTED qualification at 91980f8.
The 3-source/1-failed-task/5-UNRUN evidence and passing fixed cohort stay separate.

The separate [goal-bound experiment protocol](explicit_goal_suite.md) retains old gates/defaults.

The candidate XY (0.50, -0.30) passes object-only endpoint checks across the declared
scenes. This does not verify hand/robot collision clearance, IK, payload transfer,
release or retreat. MoveIt and existing physical/contact/home/cleanup checks remain
mandatory. No repaired physical success, hardware result or stable gate is claimed.
