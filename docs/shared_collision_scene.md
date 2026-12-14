[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_collision_scene.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](shared_collision_scene.zh-CN.md)

# Shared Static Collision Scene

This opt-in mode is a prerequisite for a controlled Python/MTC comparison.
It does not itself compare planning quality or establish physical reliability.
The existing `simplified` default and its obstacle arguments remain available.
Frozen rc.6 MTC evidence is a reference, not a current-source physical result.
The [source-bound checkpoint](../artifacts/baselines/m2_shared_collision_scene_20260927/README.md)
retains three exact readbacks, three native MTC regressions and a separate
three-trial default-scene physical regression, plus the earlier timeout.

## Launch Contract

`moveit_gazebo.launch.py` and `gazebo_pick.launch.py` accept
`scene_profile:=gazebo_world`. In this mode the SDF passed as `world` is the
source of collision geometry; scalar obstacle overrides are not used by the
scene publisher. If `static_environment_world` is also set, it must resolve to
the same file. The mounted Panda Xacro is shared with the actual MoveIt launch.
Unsupported rotations, relative frames, environment shapes and non-target
dynamic models fail closed, as described in the
[rc.6 geometry boundary](../artifacts/baselines/m2_mtc_gazebo_geometry_20260927/README.md).

For scene inspection without commanding robot motion:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch panda_manipulation moveit_gazebo.launch.py \
  world:=/absolute/path/to/frozen/world.sdf \
  scene_profile:=gazebo_world include_target_collision:=true \
  run_smoke_test:=false gui:=true rviz:=true
```

`include_target_collision:=true` is for a **static inspection**. It repeatedly
publishes the initial target collision pose and must not own a moving payload
during manipulation. Both execution launches default it to false; the task
pipeline owns target collision updates and attachment. Synthetic perception
target coordinates are still explicit launch arguments; this mode does not
silently change perception. For moving targets use the existing camera/RGB-D
path or align synthetic coordinates with the SDF.

The world contains nine boxes and an infinite floor plane. Positions are
converted from the initial SDF snapshot into `panda_link0` coordinates, using
the 0.72 m mounting transform. The floor has a zero local plane offset and a
separate pose at base Z=-0.72 m. This is not a live world-state mirror or
point-cloud/OctoMap update.

## Collision Ownership

Before its first exact-scene publication the node reads the existing allowed
collision matrix (ACM), preserves its self-collision entries, and grants only
the `robot_pedestal` / `panda_link0` mounting pair. It waits at most 45 wall
seconds by default; `scene_readiness_timeout_s` must be finite and positive.
The initial matrix merge is sent once. Subsequent geometry diffs do not restore
a stale matrix over task-specific contact permissions.

All scene messages explicitly set `robot_state.is_diff=true`. Geometry updates
must not replace attached bodies with an empty full robot state. Payload
ownership and release remain task responsibilities, not scene-publication side
effects. This correction also applies to the legacy publisher without changing
its collision sizes or launch defaults.

## Independent Readback

Use a new local experiment directory:

```bash
python3 scripts/check_static_scene.py \
  --scene-profile gazebo_world \
  --world artifacts/baselines/m2_mtc_gazebo_geometry_20260927/center_01/world.sdf \
  --reference-model-inputs artifacts/baselines/m2_mtc_gazebo_geometry_20260927/center_01/model_inputs.json \
  --output-dir artifacts/runs/exact_scene_center
```

The probe starts an isolated headless Gazebo/MoveIt graph with motion smokes
disabled. It reads actual MoveIt box/plane dimensions and global poses, requires
the exact object set and narrow mounting exception, checks base FK in `world`,
and obtains the **live** robot description through the move_group parameter
service. Collision-relevant URDF/joint and installed mesh hashes are compared
with the specified native-MTC reference. Planning configuration is explicitly
not compared in this probe.

Four attached-sphere validity requests straddle the actual floor: centers at
normal distances +/-50 mm must not contact it, while +/-5 mm must contact it
for a 10 mm sphere radius. A separate temporary attached body and task ACM pair
must survive 2.5 seconds of repeating geometry publication; the probe then
removes that body and restores the original ACM. These are collision/ownership
diagnostics, not physical grasps. All service calls share a bounded trial
deadline; failures retain their result and local logs. Each attempt records
source and world hashes, and uses an isolated ROS domain/Gazebo partition.

## Remaining Comparison Gates

Exact static geometry and collision-model equality do not imply an equal
experiment. Match start joints/fingers, target and destination poses, candidate
sets, planner parameters, budgets and stage acceptance thresholds before
comparing success, planning time, path length or clearance. At this historical
geometry checkpoint the native path did not execute controllers or ingest live
sensor candidates. Later [shared-hand development checks](shared_hand_goals.md)
include measured-state RGB-D controller execution; the controlled full-task
comparison remains open. Python defaults must not be changed merely to obtain
easier MTC passes; physical acceptance and frozen v1.0 results remain separate.
