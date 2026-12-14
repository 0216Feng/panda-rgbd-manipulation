[English](upright_yaw90.md) | [简体中文](upright_yaw90.zh-CN.md)

# Predeclared Yaw-90 Initialization

`gravity_box_face_seed_first_yaw90_v3` is a default-off diagnostic, not a new
reliability claim. It assigns the existing sole three-seed private initialization to
inventory index 2: the unchanged original pitch-zero, yaw-90 box-face grasp. The 24-pose
inventory, four admitted faces, filtering order, public route for earlier candidates,
forward/loaded checks, collision permissions, joint margin and original 40-second budget
stay unchanged. It neither reorders poses nor grants an extra search activation.

The motivating closed diagnostic recorded complete yaw-90 approach with insufficient
joint margin, so its loaded endpoint was never tested. Other admitted headings failed
their approach or loaded endpoints. This is not proof that yaw 90 is feasible; the
new entry must find and recheck a new branch under the same limits. The auxiliary SDF
obstacle remains present. V1/V2 policy values and closed results are not replaced.

Use a fresh `python_upright_yaw90_source_v3` declaration, source-bound software proof,
and explicit Python diagnostic reader admission. No post-lift refresh is mixed in.
The audit binds the exact candidate, index, measured initial state, prediction offset
and queue handoff; initial prefix and subsequent forward retries advance their proper
phase cursors exactly once. Private reverse paths are never executed.

```text
--upright-grasp-policy gravity_box_face_seed_first_yaw90_v3
```

Physical feasibility, full transport/release/retreat/home and stable v1.1 acceptance
remain unproved until independently measured. This policy is simulation-only and still
uses the upright box prior rather than visual 6D orientation.
