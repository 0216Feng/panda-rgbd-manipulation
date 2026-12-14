[English](loaded_start_alignment.md) | [简体中文](loaded_start_alignment.zh-CN.md)

# Loaded start alignment preview

A previously rejected measured start was replayed against the frozen robot
model, attached object, planning scene and controller-free MoveIt services.
Keeping the hand position fixed, a 2.90-degree alignment produced a short
Cartesian path. The final retiming service checked a 1 mm position sphere and
a rotation-vector envelope with a total angular bound of 0.08 rad. The 61-point
path passed. Moving the sphere center by 2 mm caused rejection at sample 1;
tightening the Y rotation component to 0.001 rad caused rejection at sample 7.
Neither negative case returned a trajectory.

Using the aligned endpoint and the canonical representation of the same
attached object, the private planner returned a 4.098 rad transfer by the
existing cumulative Euclidean joint-space metric, below the 4.5 rad limit.
The final service revalidated 2,201 distinct states against the unchanged
tight-Y and yaw constraints. Minimum sampled arm-to-world clearance was
6.165 mm. An earlier analysis used an L1 distance instead; that observation
is retained separately and was corrected on the same saved response without
replanning.

This is a read-only feasibility result for one recorded state. It does not
demonstrate live endpoint accuracy, grasp stability, placement, physical
safety, or release qualification.

The separate default-off `--loaded-start-alignment-policy
watched_loaded_start_alignment_v1` diagnostic is available with the watched
tight-Y/yaw profile. If a newly measured start is outside the transfer
attitude limits, it may plan one private fixed-position alignment, bounded
to 0.35 rad of cumulative joint-space path. Final retiming checks its
position/rotation envelope and clearance before the owned watched action.
New joint and object receipts after the action terminal and an independent
attachment check must validate the endpoint. The complete transfer and
placement suffix is then planned again from measured feedback. No archived
trajectory or early transfer plan is promoted. If no alignment is required,
the original route remains unchanged.
