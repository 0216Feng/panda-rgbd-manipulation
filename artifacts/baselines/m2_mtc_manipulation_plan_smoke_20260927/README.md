[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 MTC Manipulation Planning Smoke

Date: 2026-09-27. Scope: native C++ **planning only**, never controller or
contact-physics execution. Three independent process launches passed the full
task audit. This small fixed-scene smoke is not a grasp reliability benchmark.

All five runs, including two regressions, share source SHA256
`d5f22f33a316237a67c89c0dfc4651896ba3851bc0b0fb3226df361ad6bd91c4`.
Each directory retains its JSON result, configuration, eight-file source
manifest, and path-scrubbed raw log. Versions: MoveIt core 2.12.4, Panda config
3.1.0, MTC core 0.1.8. Older evidence and tags are not rewritten.

## Task and Scene

The launch imports `scene_manager.DEFAULT_SCENE`, rather than maintaining a
second scene definition. In `panda_link0` coordinates:

| Object | Size XYZ (m) | Center XYZ (m) |
| --- | --- | --- |
| table | 0.9, 1.2, 0.05 | 0.65, 0, -0.025 |
| target_cube | 0.05, 0.05, 0.08 | 0.52, 0, 0.04 |
| obstacle_block | 0.12, 0.12, 0.18 | 0.42, 0.30, 0.09 |

The complete ordered chain is: open gripper, move to pick, approach object,
close gripper, attach payload, lift, transfer, lower, release, detach payload,
retreat, return home. It contains ten motion stages and two payload scene
transitions. `GenerateGraspPose` samples four yaw orientations; `ComputeIK`,
`Connect`, `MoveRelative`, `MoveTo`, and `ModifyPlanningScene` retain actual MTC
stage semantics. The TCP offset is 115 mm along `panda_hand` Z, with a pi-X
rotation. Place IK inherits the generated attached-object frame, preserving the
grasp transform instead of targeting the palm at the object center.

The hand's named `open` state is read from the installed SRDF: 35 mm per finger.
The closed target is 24 mm per finger. Finger/payload collisions are allowed
only for the two finger links; payload/support contact is allowed at lift and
lowering. All exceptions are restored after release. Arm/payload and
obstacle/payload checks are never disabled. These are **planning contact
exceptions**, not evidence of frictional retention or contact forces.

## Independent Audit and Results

The auditor traverses the returned solution tree, checks every stage and
scene-transition boundary, and resamples full-robot states at <=0.01 rad per
arm joint and <=0.001 m per finger. Every dense state is checked for joint
bounds, self collision, and world collision against the stage-specific scene.
The four Cartesian segments additionally require bounded travel, <=2 mm
off-axis error, and <=0.01 rad orientation drift at dense samples.

It verifies synchronized finger targets, four loaded motions, attach/detach
pose continuity, restored collision permissions, >=79 mm planned lift,
<=5 mm planned placement error, and <=0.001 rad home error.

| Run | Verdict | Task construction + planning (s) | Waypoints | Dense states | Planned lift (m) | Planned place error (m) | Home error (rad) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| manipulation_01 | PASS | 0.540005 | 120 | 557 | 0.100000 | 0.000000 | 0.000097 |
| manipulation_02 | PASS | 0.573975 | 120 | 557 | 0.100000 | 0.000000 | 0.000089 |
| manipulation_03 | PASS | 0.532533 | 120 | 557 | 0.100000 | 0.000000 | 0.000094 |
| single_goal regression | PASS | 0.283916 | 8 | 39 | N/A | N/A | N/A |
| barrier regression | PASS | 0.423438 | 48 | 531 | N/A | N/A | N/A |

Elapsed time includes task construction/model setup and planning, not binary
compilation or the final independent audit. Printed placement zeros have
six-decimal precision. The separate barrier regression blocks direct transfer
and has 1.550 mm minimum sampled world clearance; the manipulation scene does
not claim that its obstacle blocks a direct path.

## Reproduction and Limits

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation panda_manipulation_cpp
source install/setup.bash
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile manipulation --scene-profile baseline --timeout-s 90 \
  --output-dir artifacts/runs/mtc_manipulation_reproduction
```

Use a new empty output directory for each launch. Add
`--rviz --hold-after-result-s 30` to inspect MTC introspection data.
Earlier development failures exposed insufficient palm clearance, a wrong
place IK frame, and an incorrect hard-coded named-open target; their local logs
remain in `artifacts/runs`, outside this frozen cohort.

The audit is discrete, not swept-volume collision certification. Gazebo world
parity, pose perturbations, controlled Python/MTC comparisons, sensor inputs,
trajectory execution, frictional grasping, and real-hardware safety remain
unverified by this artifact. `execution_performed` and
`physical_execution_verified` are false in every result.

API reference: [MoveIt Task Constructor pick-and-place tutorial](https://moveit.picknik.ai/main/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html).
