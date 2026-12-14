# Loaded Transfer Orientation

[English](loaded_transfer_orientation.md) | [中文](loaded_transfer_orientation.zh-CN.md)

The experimental Python diagnostic option `--constrain-loaded-transfer-orientation`
requires the existing private loaded-reverse configuration and shared arm retiming.
The launch parameter is `constrain_loaded_transfer_orientation:=true`; default is
false. It changes both nominal and measured loaded transfer requests, not only
the final target. It does not change other motion stages or gripper control.

The constraint uses MoveIt's rotation-vector parameterization for `panda_hand`
in `panda_link0`, relative to the object-aligned pre-place orientation. X/Y errors
are each limited to 0.05 rad; Z error is allowed up to pi. These are per-axis
rotation-vector tolerances, not a 0.05 rad cone or a payload-contact guarantee.
The existing joint endpoint goal, 4.5 rad path limit, three seeds and original
wall budget remain unchanged. Constrained planning can fail within those bounds.

The private server defaults its Panda OMPL group to joint-model state space before
creating the planning manager. For orientation requests it verifies the node flag
and actual group/named-planner configuration, including rejection of a projected
space override. Explicit false settings are not overwritten; such orientation
requests fail closed. This selects a joint-space route to avoid the pose-space path that crashed while resolving
the fixed `panda_hand` outside the arm chain. The constrained link and tolerances
are unchanged. `PANDA_PRIVATE_STATE_SPACE` records the manager configuration, not
a directly observed internal factory. Joint-space rejection sampling may cost
more planning time; the original deadlines still apply. Fresh runtime verification
is required before calling the observed crash resolved.

The planning pipeline receives the constraint normally. In addition, the private
server uses MoveIt's `KinematicConstraintSet` to recheck every sampled state after
planning/time parameterization. The final `RetimeArmTrajectory` request carries
the same constraint and checks the actual-scene retimed path again before approval.
This service interface change requires rebuilding both manipulation packages.
The existing 0.02 rad joint interpolation and 4096-sample / six-second service
bounds are preserved; this is not a continuous swept-volume or physical proof.

The independent reader binds nominal and measured requests to their pre-place
goals, rejects changed tolerances/missing query coverage and requires final
retiming constraint acknowledgement. Physical attachment drift remains subject
to the original 2 mm / 1 degree measured checks. No frozen qualification or
complete-task reliability credit follows from component tests.

Library semantics: [MoveIt KinematicConstraintSet](https://moveit.picknik.ai/main/api/html/classkinematic__constraints_1_1KinematicConstraintSet.html).
