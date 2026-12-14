[English](post_lift_refresh.md) | [简体中文](post_lift_refresh.zh-CN.md)

# Post-Lift Owned Refresh

`python_post_lift_owned_refresh_v1` is a default-off Python simulation diagnostic,
not a new formal execution profile. The initial post-probe calibration remains.
After the successful main lift, and before transfer ownership or placement-goal
compensation, at most one extra owned calibration may be applied.

The update uses the existing read/apply/read transaction in `ATTACHED_LIFT`, not
another scene writer. The original object/reference is immutable. Fresh held
feedback, positive measured lift of at least 50 mm, an acknowledged initial
model, an executed main lift, unchanged source ownership, reset-v4 settling and
complete measured-FK sampling are required. No controller, physical-object pose,
wrench or clock command is added by this update.

For the original 50 x 50 x 80 mm box, `r` is its half-diagonal. The conservative
corner-motion bound for a correction is `translation + 2*r*sin(rotation/2)`.
Its maximum is derived from the original combined envelope:
`2 mm + 2*r*sin(1 degree/2)`, approximately 2.932 mm. Translation alone must still
be at most 2 mm. This is a bound on a one-shot model correction, not a claim that
contact is safe or that collision clearance is guaranteed.

Settling, observations and model application consume the original 40-second
computation ledger; no reset or controller-wait exclusion is allowed. After
acknowledged readback, the actual payload model must again pass the unchanged
2 mm/1 degree checks. Placement keeps the original desired object goal. The
measured private transfer, descent, release, retreat and home suffix must be
replanned and checked; nominal cached paths cannot stand in for that validation.
No second refresh after transfer is permitted.

The collector additionally requires the existing guarded private-loaded route:

```text
--post-lift-refresh-policy python_post_lift_owned_refresh_v1
```

Use a NEW `python_post_lift_refresh_source_v1` declaration and clean tested
source. Default/old cohort readers refuse this policy without separate explicit
diagnostic admission. Existing failed declarations cannot be extended or
relabelled. Extra calibration and settling transactions are individually logged.

Object observations retain the simulator-pose/initial-prior provenance. This is
not visual 6D pose estimation, real-hardware calibration, holding-force control,
physical carrying qualification or stable v1.1 acceptance. Post-transfer drift
and grasp geometry still require independent physical tests.
