[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](0004-moveit-task-constructor-integration.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](0004-moveit-task-constructor-integration.zh-CN.md)

# ADR 0004: MoveIt Task Constructor Integration

Status: accepted on 2026-09-23; collision-scene increment verified on 2026-09-27.

## Context

The validated manipulation pipeline uses explicit Python-managed MoveIt action
requests and Cartesian segments. M2 calls for a C++ mainline and an independent
MoveIt Task Constructor comparison, but replacing the full execution path at
once would mix framework integration, task semantics, collision-scene behavior,
controller execution, and contact grasping in one change.

## Decision

Integrate MTC in source-bound increments. The first increment is a standalone
C++ planning smoke with a deterministic fixed Panda start state and one `MoveTo`
joint-space goal. It loads the same Panda MoveIt configuration and explicitly
selects OMPL with `RRTConnectkConfigDefault`.

The smoke is headless by default and has no dependency on Gazebo,
`/joint_states`, or ros2_control. Optional RViz startup visualizes MTC
introspection data. The runner parses the final JSON verdict, fingerprints all
runtime source files, records package versions, removes local machine paths,
and rejects any result that reports execution or physical verification.

## Consequences

MTC package loading, task construction, named-planner resolution, solution
generation, and introspection can now be tested independently of simulation
timing and controller state. Failures in later multi-stage work can therefore
be attributed more narrowly.

The initial increment does not compare MTC with the existing full pick-and-place
pipeline. It does not validate collision objects, Cartesian grasp stages,
controller execution, contact, or placement. Those capabilities must be added
as separately measured stages before MTC can be considered a replacement or a
fair full-task comparison.

## Verification

The source-bound baseline produced one solution in `0.303844 s` from the fixed
home state. The log confirms that MoveIt selected `geometric::RRTConnect`
through the requested named configuration. No trajectory was executed and no
physical result was claimed.

The second source-bound increment chained pre-grasp, transfer, and return-home
`MoveTo` stages. The complete three-motion-stage task produced one solution in
`0.299680 s`, confirming serial state propagation without execution.

The third [source-bound increment](../../artifacts/baselines/m2_mtc_collision_scene_smoke_20260927/README.md)
adds a support surface and a 4 cm cube. A deterministic collision-mesh search
places the cube so that required endpoints have at least 10 mm barrier
clearance while the direct joint transfer is blocked. Transfer joint 1 changes
from -0.35 to -0.75 rad, so this is not the same task as the older smoke.
OMPL uses a 0.001 longest-valid-segment fraction and explicit 10-second MoveTo
timeouts. Three barrier runs pass, along with single-goal and no-scene regressions.

An independent audit traverses all returned motion subtrajectories, verifies
stage order, endpoints and continuity, resamples at no more than 0.01 rad per
joint, and checks bounds plus full-robot self/world collision. Minimum sampled
world clearance is 2.290-12.628 mm. This discrete audit is not a continuous
collision guarantee or a deployable hardware safety margin.

The fourth [source-bound increment](../../artifacts/baselines/m2_mtc_manipulation_plan_smoke_20260927/README.md)
imports the Python scene manager's baseline geometry and uses native grasp/place
generators, IK, Cartesian, gripper, and payload-modification stages. Three
independent runs complete the ten-motion-stage chain. The auditor checks
stage-specific scenes, dense Cartesian translations, finger targets, payload
transitions, narrow/restored contact permissions, planned lift/placement, and
return home. The TCP was corrected to clear the palm mesh, place IK now inherits
the attached-object frame, and named-open targets are read from the SRDF.

The fifth [static-world increment](../../artifacts/baselines/m2_mtc_gazebo_geometry_20260927/README.md)
imports the physical SDF's collision boxes/plane and the mounted robot model.
Loaded geometry readback, floor FCL probes and effective model-input hashes
guard against frame/height or resource mismatches. Five bounded pitch families
and eight yaws retain 3/3 complete audited plans in each challenge family;
an unsafe old place goal is correctly rejected. Direct transfer is unblocked
for these selected branches, so no new detour claim follows from those runs.

This supports only static initial box/plane snapshots, not live Gazebo state
or general SDFormat transforms. Sensor-driven candidates, physical execution,
and an exact-scene controlled full-pipeline comparison remain open.
Planning-scene attachment models a held payload but cannot prove frictional
retention or contact forces.

The [shared-scene increment](../../artifacts/baselines/m2_shared_collision_scene_20260927/README.md)
adds the same opt-in SDF publisher to the Python launch, actual collision-model
readback and ownership probes. Geometry messages must be robot-state diffs and
must not restore stale ACMs. Current-source MTC regressions pass, alongside a
separate default Python physical regression; its earlier timeout is retained.
Only the geometry/model prerequisite is closed. Task policy and execution
equivalence remain unproven.
