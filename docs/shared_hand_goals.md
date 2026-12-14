[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_hand_goals.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](shared_hand_goals.zh-CN.md)

# Shared Hand Goal Policy

Development, 2026-10-03. `gripper_command_policy:=shared_hand_goals_v1` is
opt-in and requires `grasp_candidate_policy:=shared_palm_v1`. Existing defaults
remain `legacy`: Python opens at 0.04 m, closes at 0.022 m in the Gazebo launch,
and performs staged 0.028 m release before reopening. Historical results do
not change.

The shared nominal goals are **0.035 / 0.024 / 0.035 m per finger**, for initial
open, close and a single release. Both controllers command the two physical
finger joints. Python skips only its intermediate release command; subsequent
release-settle, tactile and physical motion checks remain. Native MTC consumes
and validates the same goal vector, plans explicit open/release targets, and
audits endpoints. The collector checks actual native command ordering and
dual-finger endpoints, not just the declared goals. Python records the actual
sent trajectory positions/times/action and retains every retry.

This **does not match controller dynamics or all contact semantics**. Python
uses two position-only points, 2.0 s target time and controller-default goal
tolerance; MTC expands/retimes its interpolated hand trajectory and supplies
4 s goal tolerance. Python retains measured-endpoint/contact-limited acceptance,
tactile supervision, retries and release-settle checks; MTC requires successful
action completion and checks measured endpoints. These differences must not be
attributed to the planning framework. Initial feedback, perception snapshots,
IK/time budgets, arm retiming and full-task success criteria remain open.

Predeclared development checks: one default-world RRTConnect measured-state
RGB-D MTC physical smoke with strict native shutdown, then one fresh-world
Python RGB-D physical smoke with the same shared candidate/hand goals. Keep
either failure. Neither check is a formal paired reliability cohort.

The frozen `706df8f` native check passed: 0.100616 m lift, 0.001104 m placement
error, measured return home, 17 clean process exits, and unchanged pre/post
Release profile. Actual hand commands end at 35/24/35 mm. The separate Python
check failed its tactile release gate after two 35 mm release commands; left
finger contact persisted. It is not a physical success. Both selected
`shared_palm_v1_pitch-20_yaw00`; that coincidence does not match their budgets,
controller dynamics or success criteria.

Diagnosis found a deterministic placement-input defect: shared `place_pose`
is already a hand goal, but Python compensation used its XY as the object
center, applying the tilted palm offset twice (39.332 mm in this case).
Placement endpoint lookahead had the same error. The correction uses the
literal `shared_grasp_contract.place_center`, including its explicit height,
for both lookahead and execution; it keeps the selected hand orientation and
does not change legacy semantics or candidate literals. Missing/malformed
contracts fail closed. This proves the coordinate correction, not the cause
of every persistent contact. Predeclared follow-up: one new-source Python
check in a fresh default world, keeping any tactile/physical failure and all
original checks. No safety, contact, fraction or placement threshold changes.

The `ef2745d` follow-up failed at the sixth descent stage: fraction 0.500 versus
required 0.980. Compensation was 0.216 mm rather than the original 39.913 mm;
release and home did not complete. All three source-bound checks, including both
failures, are [archived separately](../artifacts/baselines/shared_hand_checks_20261003/README.md)
with 525 verified Git file bindings. At that checkpoint the actual rejected-path
collision pairs had not been diagnosed. The later
[bounded live-scene diagnostic](rejected_execution_descent.md) recorded a wrong
attachment rotation and table/payload contact. A separate
[attachment-ownership repair smoke](../artifacts/baselines/candidate_attachment_repair_20261003/README.md)
passed independent physical validation without changing contact permissions;
it does not close the controlled-comparison or formal release gates.

```bash
python3 scripts/run_mtc_gazebo_smoke.py --native-services --require-clean-shutdown \
  --grasp-candidate-policy shared_palm_v1 --gripper-command-policy shared_hand_goals_v1 \
  --output-dir artifacts/runs/shared_hand_native_20261003
python3 scripts/run_shared_hand_python_smoke.py \
  --output-dir artifacts/runs/shared_hand_python_20261003
# After the placement correction has been committed and rebuilt:
python3 scripts/run_shared_hand_python_smoke.py \
  --output-dir artifacts/runs/shared_hand_python_place_fix_20261003
```

Source must be committed first. Shared native captures bind the Release compiler
arguments, object and installed executable hashes before and after execution.
That is local build provenance, not clean-environment reproduction. Python's
existing benchmark termination path does not prove strict shutdown; its result
explicitly retains `strict_shutdown_verified=false`.

This is one prerequisite of the [open v1.1.0 plan](releases/v1.1.0-acceptance.md),
not completion of its controlled comparison or physical/safety release gates.
