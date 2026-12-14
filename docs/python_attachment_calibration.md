[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](python_attachment_calibration.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](python_attachment_calibration.zh-CN.md)

# Python Owned Attachment Calibration

The default translation policy is described below. An explicit
[pose calibration option](attachment_pose_calibration.md) also tracks simulator
rotation changes and derives the upright object placement through the full transform.

The shared-contact physical pipeline previously updated its candidate's
hand/object transform after a successful probe, but the phase owner retained the
old attached model across contact-only changes. Private prediction and actual
scene timing checks could therefore use different payload transforms.

Shared-contact, physical-probe mode now uses
python_owned_attachment_calibration_v1. Legacy candidate-only calibration stays
unchanged outside that mode. This fixes active model adoption, not complete
Python/native policy or sampling matching.

## Transaction

Freeze a fresh simulator world reference before robot motion, or after an
admitted measured rollback before reapproach. After the original successful
lift probe, collect a fresh stationary held-state snapshot. Require nine finite
joints, arm/finger speed limits 0.02 rad/s and 0.002 m/s, fingers at 0.024 +/-0.004 m,
and original joint header/receipt, simulator receipt and latest stationary TF
ages <=150 ms. A steady-clock retry timer waits at most 150 ms without blocking
ROS clock callbacks or rewriting timestamps.

Use simulator translation plus nominal object orientation prior, preserving the
visual-center bias. This is not visual 6D, object-orientation measurement or force
calibration. The correction envelope remains 20 mm.

Only in the existing ATTACHED_LIFT phase, perform read/validate/apply/read:

1. Verify the phase-owned nominal box and collision matrix.
2. Refresh stationary observation; reject joint/payload/hand drift.
3. Apply only the target attachment pose. No world object, joint state, color,
   transform, padding/scaling or ACM write is included.
4. Require apply acknowledgement, matching readback and another fresh unchanged
   observation. Record original clock/receipt stamps and transaction boundaries.
5. Commit candidate pose and continue lift only after verification.

Each RPC keeps its existing 2 s bound; the entire transaction, including
freshness alignment, keeps 6.15 s. Observation drift limits are 1 mrad for arm,
0.1 mm for fingers and 2 mm for payload/hand translation. Concurrent updates,
foreign ownership, changed permissions, stale/moving data, timeout or mismatched
readback stops the task. There is no silent rollback after an uncertain apply.
The protocol is bounded owner admission, not a distributed lock or compare-and-swap.

Contact-only transitions subsequently retain the newly measured owned model.
Prediction and final timing source expectations bind the updated owner event.
Recovery gets a new frozen reference; current calibration never reuses an
after-probe position as its initial reference.

## Evidence and Frozen Replay

Actual events retain proposal inputs, before/expected/observed scenes, pre/post
observations, acknowledgement and raw wall/ROS clocks. Replay recomputes the
transform, correction, stability, scene-only change and elapsed budget.

New-format frozen replay loads calibration dependencies only from the bound
manifest and verifies their SHA. Old-format replay does not require the new
module. Missing new dependencies fail instead of importing current source.
The first old-format unconditional-import regression remains preserved.

Software prerequisite: 2911 Python +309 C++ =3220 distinct passing cases.
Eighteen CTest wrappers and focused repeats are not additional cases.

## Frozen Physical Matrix

After clean source commit, run exactly three serial fresh worlds, without GDB:
Python corrected shared calibration, native calibrated suffix, native calibration
off. Retain shared initial admission/nominal geometry/hand/contact/final timing,
upright preference, measured recovery, home, physical trace and rotation checks.
No force/source injection or relaxed limits. Reuse snapshot
afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519 without acquisition
or restamping. Python/native total bounds stay 300/240 s.

Retain every terminal and failure. Missing task/result, missing Stop
acknowledgement or unconfirmed owned cleanup stops the matrix without restarting.
A terminal failed capture with confirmed cleanup remains failed and the next
declared case runs. Require actual Python calibrated-owner transaction and
subsequent source binding, native reuse/suffix evidence where applicable, and
complete independent physics/upright/home/clean exit.

This small matrix is not formal reliability, causal failure-rate improvement or
proof of identical FK/TF sampling and planning/recovery budgets. Larger matched
physics/recovery/safety, carrying rotation, custom OMPL quality/ablation, clean
reproduction and stable v1.1.0/M2 gates remain OPEN.

## Observed Outcome

The frozen checkpoint
retains complete capture states SUCCESS/SUCCESS/FAILED; all three tasks and
independent physics checks pass. Native calibration-off requires Gazebo SIGKILL
after acknowledged Stop, so its capture remains FAILED with confirmed cleanup.
Python's one calibration and 11 subsequent attached timed commands replay with
the updated owner; all 101 private predictions precede calibration, so no
post-calibration private prediction runtime coverage is claimed. Residual
carrying rotation and unmatched sampling/budgets remain open. No failure is
replaced and no stable acceptance or framework ranking is inferred.
