[English](upright_grasp.md) | [简体中文](upright_grasp.zh-CN.md)

# Gravity-Aligned Grasp Conditioning

`gravity_box_face_grasp_v1` is a default-off Python simulation diagnostic. It
retains the original shared 24 poses, but admits only zero-pitch candidates whose
actual quaternion makes tool Z point down and the closing axis align with a
horizontal box-face normal. For the declared upright box these are yaw
0/90/180/270 degrees, four candidates. It does not alter their poses, obstacles,
fingers, gains, friction or collision permissions.

Screening happens before OMPL through an iterative queue scan. Every inventory
slot is retained with a numerical decision and original-budget admission. The
20 filtered candidates remain explicit failed/not-planned records; malformed
data is fatal, not a silently omitted candidate. A filtered candidate cannot be
selected or promoted to feasible.
Each physical close, including measured recovery, is checked again against the
gravity/face predicate and bound to its command-history index. A corner-oriented
recovery stops before closing; screening alone cannot authorize it.

The existing planned-open reverse search is reused for an upright candidate's
typed geometric preclose failure. Without this new flag, eligibility remains
restricted to the original +/-20 degree poses. Both modes retain one activation,
three seeds, complete reverse fraction, unchanged joint margin and collision
checks, and the original 40-second ledger. Reverse paths are never executed;
the complete forward connection/approach and loaded suffix still have to pass.

```text
--upright-grasp-policy gravity_box_face_grasp_v1
```

This requires the guarded private-loaded route and a NEW
`python_upright_grasp_source_v1` input declaration. Post-lift model refresh is
disabled to isolate grasp geometry. Default/old readers refuse the new policy
without separate explicit diagnostic admission. It cannot close a previous
failed declaration or award stable qualification.

Gravity alignment is a candidate constraint, not proof of gripping stability or
of upright motion throughout transport. Reachability, the complete task, measured
2 mm/1 degree attachment consistency and physical placement still need actual
validation. Object orientation uses the existing upright-box prior, not visual
6D estimation. No real-hardware or v1.1 stable acceptance is claimed.
The separately versioned [seed-first initializer](upright_seed_first.md) addresses
initial pose-goal planning failures without inventing a Cartesian rejection.
