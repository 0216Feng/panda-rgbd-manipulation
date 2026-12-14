[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_planned_open.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](native_planned_open.zh-CN.md)

# Native Planned-Open Approach Admission

Development work, not a stable release or matched reliability study.

Frozen captures
retain the initial complete-capture failure and the separate precision-fix pass.
The latest source passes 2526 distinct software cases and a ten-motion physical
normal task with independent home feedback and 17/17 clean process exits.
Native failed-lift recovery and full controlled alignment remain open.

The shared-contact MTC path previously allowed finger/payload contact before
generating the approach. The new wrapper filters every returned complete
approach path in a private `READY_WORLD` scene with both fingers set to the
existing 35 mm open target. Rejected solutions retain their reasons and cannot
be selected. All unrelated world geometry and collision permissions remain in
the private clone; the source scene is checked for non-mutation.

The selected approach is audited again. Immediately before its controller
command, a bounded full GetPlanningScene RPC supplies a fresh source. The
retimed path is checked privately and the recorded controller positions must
exactly match that checked seven-joint path. No global contact permission or
controller tolerance is weakened.

Sampling checks every waypoint and interpolates arm joints at a maximum
0.01 rad per component, with a 4096-state bound. This is discrete full-robot
collision checking, not continuous collision detection or a scene transaction
lock. Archived scene scopes retain payload ownership/geometry and named ACM;
they do not claim a complete world snapshot. The effective model/world inputs
remain separately source-bound. Synthetic fixtures test rejection mechanisms,
not actual Panda geometry or physical grasp success.

## Predeclared Validation

1. Focused tests, Release build and full Python/C++ regressions, retaining failures.
2. Freeze a clean source commit before physical capture.
3. Exactly one fresh-world native normal smoke with existing shared candidate,
   hand goal, hand execution and contact policies, native service lifecycle,
   measured home feedback, scene readback and strict shutdown. No new retry or
   threshold changes. Retain a failed capture as failed.
4. Replay original and normalized source-bound evidence, including historical
   attempts under their original verifiers, and archive software/physical logs.

This adds native initial-approach admission only. Native failed-lift recovery,
fresh recovery admission, calibration/start/scene/budget alignment, source-RPC
fault probes and matched repeated formal acceptance remain open. A single
passing capture cannot complete v1.1.0 or justify a planner ranking.

## Precision Follow-Up

The single predeclared capture at `602ae8c` completed all physical motions,
home and cleanup, but the complete capture is **FAILED**: hand audit positions
used nine-decimal serialization while controller records used round-trip
precision. Keep that original result and verifier unchanged. The fix shares
one precision selector for audit and command records; exact binding is not
relaxed. After full software regression and a new clean source commit, run
exactly one separate fresh-world normal capture under the same protocol.
Archive both source-bound outcomes, not a pooled success rate or a rerun that
replaces the original failure.
