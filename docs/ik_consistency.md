[English](ik_consistency.md) | [简体中文](ik_consistency.zh-CN.md)

# Bounded IK Wrist Consistency

Model binding: [actual IK domains versus conservative quality metrics](ik_model_binding.md).

`consistent_wrist_endpoint_survey_v3` is a separate, default-off read-only diagnostic.
V1 original seeds and V2 unconstrained warm-start observations remain unchanged.
The normal pick pipeline still uses its original endpoint seeds; this is not a physical fix.

Only guided seeds1/2 request `ik_joint7_consistency_rad=0.05`. Seed0 and all older clients
keep zero, which uses the original IK call. Nonzero requests require IK mode, acknowledged
READY_WORLD source and request-local ATTACHED_DESCENT prediction. Other modes/phases,
nonfinite values, negative values and unregistered windows are refused.

The service uses the installed RobotState consistency-vector overload. The matching
[MoveIt 2.12.4 KDL implementation](https://github.com/moveit/moveit2/blob/2.12.4/moveit_kinematics/kdl_kinematics_plugin/src/kdl_kinematics_plugin.cpp#L340-L365)
uses these limits during reseeding and acceptance. No generic lock-option behavior is assumed.

In verified panda_arm order, six entries cover the full original joint domains; joint7
has the 0.05 rad neighborhood. The whole joint7 window must fit the original0.01 normalized
joint margin. The exact pose, bounds/FCL callback, three seeds, 12 query ceiling,
0.2-second solve, six-second service/4096 work bound and original40-second task ledger remain.
No extra IK attempt or scene writer is introduced.

The actual vector, model bounds, source seed, application flag, solution availability,
returned joint7, direct absolute delta and verification are recorded and independently
replayed. A solver returning outside the window is rejected before any result acceptance.
Unavailable solutions stay null, not a fabricated zero delta. The scalar must match the
actual returned RobotState and retained endpoint report.

Consistency rejection can precede the collision callback: zero callback proposals do not
mean a collision-free or globally infeasible target. Failed queries keep their typed
outcome and remaining seeds; malformed evidence stops instead of geometric retry.

```text
--endpoint-survey-policy consistent_wrist_endpoint_survey_v3
```

Use a fresh `python_consistent_wrist_endpoint_source_v3` declaration and new source-bound
native build/test/runtime proof. Rebuild the C++ service interface and Python package,
not the pinned sensor with a different build type. Four action paths stay blocked, the
ordinary task remains FAILED by observation design, and no qualification is awarded.
Actual endpoint progress must precede nominal/measured loaded-branch integration and a
new complete physical task; stable v1.1 acceptance is still incomplete.
