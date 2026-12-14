[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](execution_scene_readback.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](execution_scene_readback.zh-CN.md)

# Native Execution Scene Readback

Development policy `payload_acm_readback_v1`, opt-in and disabled by default.
This is a prerequisite for the [v1.1.0 controlled comparison](releases/v1.1.0-acceptance.md), not stable acceptance.

The source-separated actual checks
retain two development failures and a complete 27-readback physical success.
An independent finite-composition follow-up
adds overflow rejection and rechecks the complete physical task on its own source.

## Contract

- After every acknowledged scene update and immediately before every recorded
  controller command, query `/get_planning_scene` with a two-second total wall
  budget. A 50 ms scheduling allowance is graded explicitly; at most 64 requests.
- Exactly one owner of `target_cube`: a world object or an attachment, never both.
  Reject other attached objects, missing/duplicated ownership and REMOVE records.
- Require the known 50 x 50 x 80 mm box, complete finite unit-quaternion poses,
  and matching frames. Compare composed object/primitive transforms with 1 um
  position and 1e-5 rad angular tolerance, including quaternion double cover.
- Attached payloads must use `panda_hand`; touch-link sets must match the actual
  native plan. Reject duplicates. No new touch links or contact permissions.
  An empty planned set is valid: the captured native plan uses explicit finger
  ACM entries, not implicit touch-link permissions. Empty/nonempty mismatch fails.
- Compare named ACM permissions with MoveIt's `getAllowedCollision`, independent
  of ordering and omitted all-denied rows. Require identical defaults; include
  every name from both snapshots. Reject malformed matrices and changed permissions,
  including an explicit rejection replaced by a permissive default. Raw diagonal
  flags are checked separately. Boolean ROS snapshots do not prove callback predicates.
  See the pinned [MoveIt 2.12.4 implementation](https://github.com/moveit/moveit2/blob/2.12.4/moveit_core/collision_detection/src/collision_matrix.cpp).
- Retain raw expected/observed scoped ROS YAML (17-digit floating-point precision), phase, sequence, wall duration,
  verdict and errors. Independent Python replay checks the snapshots and immediate
  command ordering, not just native match flags. Failure terminates subsequent commands.

## Reproduction

Build/install both packages in Release, commit source, and source ROS/install.
Then run a separate fresh-world development capture:

```bash
python3 scripts/run_mtc_gazebo_smoke.py \
  --output-dir artifacts/runs/native_scene_readback_smoke \
  --native-services --require-clean-shutdown --observe-home-feedback \
  --grasp-candidate-policy shared_palm_v1 \
  --gripper-command-policy shared_hand_goals_v1 \
  --gripper-execution-policy shared_hand_execution_v1 \
  --verify-execution-scene
```

The installed executable must match the source-bound Release build after verified
CMake RPATH removal. Success additionally requires all ten controller motions,
independent physical lift/upright placement, post-terminal home feedback and clean
shutdown. Keep every attempt, including failures, under its own source binding.

## Limits and Next Gate

This is a discrete service-response guard, not a transaction lock or continuous
collision proof. Joint feedback and unrelated world geometry are excluded from
these snapshots; their existing audits remain separate. The expected attachment
transform is the plan's transform, not a measured contact/TCP calibration.

Python currently removes the world target during approach and release clearance;
native MTC retains it and stages finger/support ACM permissions. These policies
are **not matched**. Use the actual snapshots to design a common target-preserving,
phase-scoped policy, validate both backends and then freeze the full matched task
matrix. A smoke pass cannot establish reliability or complete v1.1.0.
