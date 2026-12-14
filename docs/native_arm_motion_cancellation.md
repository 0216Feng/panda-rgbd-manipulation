[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_arm_motion_cancellation.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](native_arm_motion_cancellation.zh-CN.md)

# Native Arm Motion Cancellation

The [eight-capture archive](../artifacts/baselines/native_arm_motion_cancel_20261015/README.md)
retains the initial failed source-contract grade and separate repaired four-world
qualification. Latest software count is 3540; probe audits are not successful picks.

The opt-in native_arm_cancel_probe uses the first MTC arm command after one
strictly verified initial open. It shares the Python measured-motion contract:
at least .01 rad in one arm joint, complete finite nine-joint feedback, advancing
original stamp, header/receipt ages <=.5 s, <=2 steady seconds, .02 s polling.
No timed fallback, later hand/arm command, attachment, retry or home is permitted.

Use explicit --probe-arm-cancellation --owned-execute-trajectory with guarded
shared nominal geometry/contact/candidate/hand/timing/FK policies, the frozen
controlled RGB-D snapshot, original 40 s allowance and 240 s outer deadline.
No simultaneous wrench/source/budget fault, debugger or home observer.

## Raw Evidence

Native raw controller commands, original quiet start, trigger, UUID acknowledgement,
wrapped terminal UUID and CANCELED status are graded directly. No Python task events
are synthesized. Bind hand then arm waits, send/accept/cancel/completion times and
failed terminal to one original budget ledger. Every controller exclusion now
requires its immediately preceding same-label/same-time admission.

Native exclusion lasts through the task-thread cancel observation; its wait ends
with request_completed=false because the operation throws its original failure.
Python excludes through the mapped result callback and records transport completion
true. Preserve these different scopes instead of relabeling either one.

Verify the first hand waveform, raw collision sweep and measured endpoint; verify
the actual retimed arm command and dense whole-robot audit. Geometry prefix scope
requires the five planned Cartesian audits but no unexecuted retimed Cartesian
stages. It cannot pass the unchanged full-task geometry checker or set the deferred
whole-task trajectory_validation_passed flag true. Later preclose/probe/calibration/
placement/home outcomes are not awarded before execution.

A separate read-only native ROS collector uses the same post-terminal joint window
and limits as Python: 1 s, maximum 2 s, at least three advancing tail samples spanning
.2 s, ages/gaps <=.5 s, arm/finger speeds .02 rad/s and .002 m/s, tail displacement
.001 rad and .0001 m; final arm displacement from original command start >=.01 rad.
Keep the expected task/physics FAILED even when protocol and stop audit pass. A
clean task-process exit is allowed only for the exact injected reason and confirmed
owned cancellation, never arbitrary failure or task-success promotion.

## Declared Matrix

After full software checks and a clean commit, run four serial fresh worlds on
that same source: native arm cancel, Python arm cancel, native normal pick, Python
normal pick. Use the same input/world and owned execution capability; require actual
load/ready markers, no legacy execute-capability load, unchanged runtime/library
fingerprints and strict Stop/owned cleanup. No replacements or pooled old/new rates.
Missing terminal, Stop, cleanup or runtime identity stops the matrix. A retained
failed terminal with confirmed cleanup may precede the next declared case.

One probe per backend and one normal pick each is development qualification, not
a formal fault/reliability cohort or algorithm ranking. IK, stage/search/transaction
differences, physical 60 s timeout and late/denied faults, foreign TEM arbitration,
larger fixed/random/obstacle batches, OMPL ablation, clean reproduction and stable
v1.1.0/M2 gates remain OPEN. All behavior is simulation, not hardware certification.

## Input-Source Contract Repair

The first same-source matrix retains a FAILED native probe: its cancellation was
acknowledged/CANCELED, but the reader incorrectly required detected_center_verified
true for a controlled historical RGB-D snapshot. The existing source contract
correctly requires false, plus controlled_live_guard_verified, exact canonical
snapshot binding and the unchanged .5 s / 5 mm guard. Do not relabel that input as
a fresh detection or regrade the old capture.

After new full Python checks, freeze a separate reader-only repair commit and run
the same four declared worlds again. Keep C++ producer, capability library and
physical limits unchanged; bind both cohorts separately and retain every result.
No formal gate is awarded by this repair or a small matrix.
