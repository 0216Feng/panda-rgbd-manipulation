[English](upright_seed_first.md) | [简体中文](upright_seed_first.zh-CN.md)

An optional [bounded IK initial guess](grasp_ik_prior.md) is a separate development
input; it is not a cached executable state or a change to the original seed bound.

Related: [single-goal IK rejection observations](prediction_ik_diagnostics.md).
Separate diagnostic: [predeclared yaw-90 initialization](upright_yaw90.md).

# Screened Upright Seed-First Initialization

`gravity_box_face_seed_first_v2` is a separately named, default-off simulation
diagnostic. V1 and its frozen input purpose remain unchanged. The same four
gravity/box-face poses are admitted from the original 24-candidate inventory;
all filtered rows and original geometry remain recorded.

For the first screened pose, private initialization runs before the public
pre-grasp pose-goal request: collision-aware grasp IK, complete upward reverse
path, then a private joint-goal prefix from the measured initial state. There is
no prerequisite failure, fabricated rejection or executed reverse trajectory.

The first prefix is queued for the existing forward/cartesian/loaded admission.
It advances the joint-planning cursor once. If a later real geometric forward
rejection consumes another seed, the new prefix replaces the current Cartesian
slot; it cannot advance the joint cursor again. Exhaustion before queueing ends
in the joint phase; exhaustion after queueing ends in the Cartesian phase.

The existing one activation, three fixed seeds, planned-open fingers, collision
permissions, joint margin and original 40-second ledger remain. No controller or
global scene writer is added. Every actual close, including recovery, still has
to be gravity/face aligned. Post-lift refresh is not mixed into this experiment.

```text
--upright-grasp-policy gravity_box_face_seed_first_v2
```

A NEW `python_upright_seed_first_source_v2` declaration, clean tested source and
separate diagnostic reader admission are required. A successful prefix is not a
successful task; measured transfer/descent/release/retreat/home and independent
physical results remain mandatory. V1 planning failures are not replaced.

Published screening replay uses row ID/index/decision plus the frozen full
inventory. The existing serializer intentionally removes internal candidate
copies and ROS trajectories; the reader no longer requires that private field.
If an internal copy is present, it must still match the indexed original.
This interface repair does not alter saved verdicts or confer qualification.

This uses the existing upright-box prior and MoveIt/OMPL engines. It is not
visual 6D pose estimation, a constrained whole-path carry guarantee, real-hardware
validation or completed v1.1 stable acceptance.
