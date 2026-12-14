[English](wrist_seed.md) | [简体中文](wrist_seed.zh-CN.md)

# Goal-Conditioned Panda Wrist Seeds

Separate V3 verification: [bounded IK consistency](ik_consistency.md).

`goal_conditioned_wrist_endpoint_survey_v2` is a separately named, default-off,
read-only observation mode. Original V1 declarations, seed values and results remain
unchanged. **The normal pick pipeline does not use this seed policy yet.** Actual
nominal/measured loaded-branch integration and complete physical validation remain required.

Offline KDL FK on twelve recorded collision candidates agrees with their hand goals
within 6.19e-7 m / 8.46e-7 rad. A single wrist-offset identity reproduces KDL link5
origins within 1e-9 m. This identity is geometric conditioning, not a replacement FK/IK
engine or a new mesh collision checker. The numeric, path-free fixture is explicitly
model FK data, not a physical pose measurement.

The supported source Panda chain has coincident joint6/link5 origins, joint7 x-offset
0.088 m, fixed flange z-offset 0.107 m and the registered hand yaw/joint7 soft limits.
The actual WORLD_OBJECT_GEOMETRY reply must contain the unchanged static auxiliary box;
its world or panda_link0 pose is normalized with the registered mounting transform.
The model bytes are bound to the capture source manifest and actual node metadata.

The proposed joint7 points the model wrist-origin offset away from the auxiliary center
in the requested hand's local plane. Only joint7 in the original two home/elbow seeds
changes. Seed0, all other joints, fingers, payload, exact hand goal, candidate inventory,
collision permissions, three-seed/12-query cap, 0.2 s IK, six-second service and 40-second
task limits remain. Out-of-margin or unsupported geometry is refused, not clipped.
Every result must still pass the existing private KDL/MoveIt bounds/collision checks.

```text
--endpoint-survey-policy goal_conditioned_wrist_endpoint_survey_v2
```

Use a fresh `python_wrist_endpoint_source_v2` declaration. Four action routes stay blocked
before SDK sends. Observation completion remains separate from the ordinary FAILED task;
no manipulation, reliability or qualification is awarded. Suggested wrist points outside
an AABB do not prove full-arm IK, other-link clearance, loaded paths or physical grasping.

The planned next step, conditional on actual fresh endpoint improvement, is to reuse
the verified policy in both nominal and measured loaded-branch checks, then run a new
complete grasp/lift/transport/place/retreat/home task with all original physical gates.
