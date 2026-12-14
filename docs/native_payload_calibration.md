[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_payload_calibration.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](native_payload_calibration.zh-CN.md)

# Native Measured Attachment and Replacement Suffix

Opt-in native_measured_attachment_suffix_v1; default none preserves legacy
execution. This implements actual post-probe native model adoption and remaining
task replanning, not complete Python/native calibration matching.

After the original 30 mm probe passes its 15 mm measured lift check, acquire the
full authoritative scene within the existing 2/2.05 s source bounds. Require the
expected ATTACHED_LIFT owner/ACM, stationary fresh nine-joint feedback, and a
distinct simulator position sample within 150 ms. Source/measured joints agree
within 1 mrad for arm and 0.1 mm for fingers.

The calculation matches Python's existing geometric rule:

measured_object_world.translation = nominal_object_world.translation + current_simulator_position - initial_simulator_reference

Keep the nominal object orientation prior, then transform the object into the
measured hand's FK frame. The initial reference is frozen before motion and its
capture freshness is retained. A 20 mm correction envelope rejects wrong frames
or excessive movement. This uses simulator translation feedback after grasp;
it is not visual 6D estimation, measured object orientation or force calibration.
It preserves the original visual-center bias rather than replacing perception
input with ground truth.

Construct a private calibrated attached scene. Reuse the same MTC place/release/
retreat/home stages after the remaining 90 mm lift, starting from measured joints.
The new task gets only original task planning budget minus already consumed
planning time, not a fresh full budget. Dense bounds/FCL, phase, continuity,
Cartesian, placement/uprightness/home and coverage checks still apply. Require
stationary joints and payload drift <=2 mm after planning, verify the old owner,
apply and read back the new attachment, then replace the old segment list. The
new MTC task remains alive throughout execution. Failure never falls back to
the old nominal suffix.

Original nominal plan metrics and newly audited suffix metrics remain separate,
including on an audit exception. Actual controller goals, retiming and scene
readbacks bind the replacement six-motion suffix. Old planned Cartesian records
remain explicitly superseded rather than being called executed calibrated paths.

## Frozen Development Matrix

After full regression and a clean source commit, run exactly three serial fresh
worlds: native shared timing with calibration off, native shared timing with this
policy, and Python shared timing with its existing calibration behavior.

Keep upright cost bias, guarded shared initial admission, nominal geometry,
hand/contact, measured recovery, physical trace/rotation, home and clean shutdown.
Reuse historical snapshot
afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519 without reacquisition
or restamping. Native/Python total bounds stay 240/300 s. No disturbances,
threshold relaxation, replacement trials or performance/reliability ranking.

Retain every terminal outcome. Missing task/result, missing Stop acknowledgement
or unconfirmed owned cleanup stops the matrix without restarting. A terminal
failed capture with confirmed cleanup remains failed and the next declared case
runs. Passing requires both actual calibrated-suffix proof (when enabled) and
independent full physics/upright placement/home/clean exit.

Python still updates its planning candidate while its contact owner freezes the
attached model across contact-only changes. That transaction must be corrected
before claiming shared active attachment calibration. FK/TF sampling, budgets,
carrying rotation, Gazebo hang root cause, formal safety/reliability, custom OMPL
quality and stable v1.1.0/M2 gates remain OPEN.

## First Matrix and Repair Protocol

The first source 3da4edb6a1767de304ae6a1413853673bbff9788 retains SUCCESS / FAILED /
SUCCESS. Native calibrated execution stopped after the probe because the
implementation incorrectly used the recovery open-hand validator. Actual
finger positions were 0.025132512/0.025132416 m; the unchanged recovery rule
correctly rejected them as not open. Gazebo stopped cleanly; the failed task
exited with code 1 and is not regraded as a clean successful capture.

Repair adds separate held-state feedback admission: same complete finite joint
state, stationary velocity and 150 ms freshness requirements, with fingers at
0.024 +/-0.004 m, matching the existing execution endpoint tolerance. Recovery
open-hand admission remains unchanged. Regression explicitly checks both rules
against the captured held snapshot and an open snapshot.

After full regression and a new clean source commit, execute exactly three
additional source-separated fresh worlds: native calibrated, native calibration
off, Python existing behavior. Use all original policies, inputs, bounds and
terminal/cleanup rules. Keep the first matrix and its tests separately; these
new attempts never replace it or establish causal reliability.

## Observed Repair Boundary

The source-separated archive
retains the initial SUCCESS/FAILED/SUCCESS matrix. Repair native calibration
passes full physical/home/clean exit with actual suffix proof; the next native
calibration-off case hits 240 s without a task terminal and requires task SIGKILL.
The third repair case is not started. Repair software passes 3131 distinct
cases, but the matrix remains incomplete and stability is not established.
Diagnose the native blocking stack before a new matrix; keep all verdicts.
