[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_lift_probe.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](native_lift_probe.zh-CN.md)

# Native Measured Lift Probe and Rollback Prelude

This opt-in development increment implements physical measurement and a bounded
released-world rollback, **not native recovery continuation or stable acceptance**.
The legacy ten-motion task remains the default. No new release tag is created.

## Runtime Boundary

`native_measured_lift_probe_v1` adds one collision-checked 30 mm Cartesian motion
after closing and attaching the planning payload. Execution requires strict arm
and hand controller results and measured endpoints. After a 0.5 s wall-clock
settling interval, two distinct fresh world Pose receipts must show at least
15 mm actual object lift. Headerless poses retain receipt clocks, not invented
sensor acquisition stamps. Before closing, measured object drift from the first
physical reference must be at most 2 mm; this reference does not replace the
RGB-D target used for nominal planning.

When the measured lift fails, send one strictly checked 35 mm recovery-open goal.
Retain its actual controller terminal and stopped nine-joint feedback. Admission
uses the existing ten-pose, post-open contact, supported-upright, stability,
freshness, reference-envelope and three-second limits. A bounded 32-pose buffer
selects actual receipts at least 30 ms apart; separate latest receipts serve the
probe. No pose, contact, controller or collision gate is relaxed.

Acquire a fresh full planning scene (components 1023) within the two-second RPC
budget. Build the private READY_WORLD scene at the admitted canonical world pose,
check the robot state, recheck release identity, atomically remove the attachment
and add the world object, verify acknowledged payload/ACM readback, then recheck
release identity. Archived YAML scopes cover payload/ACM, not the entire world.
There is no scene lock or continuous-collision guarantee.

After verified rollback the task **stops FAILED**: no reapproach, retry, placement
or home command follows. An independent one-second feedback window checks
stationarity, without commanding motion. A successful diagnostic means only
that the failed-probe rollback and clean shutdown were verified; the task and
physical trial remain FAILED. Controller failure is never promoted.

The normal opt-in task has eleven motions and returns home. Its existing nominal
lift follows the new probe, so its total motion differs from the Python task.
Calibration, start/scene/planner-budget parity and matched comparisons remain open.

## Predeclared Development Capture

After Release build, full regression and a clean source commit, collect exactly
one fresh-world capture of each case serially, retaining all failures:

| Case | Profile | Real world force (N) | Delay / duration (sim s) | Expected task |
| --- | --- | --- | --- | --- |
| Normal | none | none | none | SUCCESS, physical placement and home |
| Failed probe | probe_down_8n_v1 | [0,0,-8] | 0.15 / 0.8 | FAILED, verified rollback and stationarity |
| Failed probe | probe_down_16n_v1 | [0,0,-16] | 0.15 / 0.8 | FAILED, verified rollback and stationarity |

Retain actual ARMED/APPLIED/CLEARED lifecycle events within the measured probe
window. An untriggered fault, invalid injection, missing measurement, controller
failure, unsafe release admission or unknown cleanup remains a failed capture.
No set-pose, fixed attachment, skipped hand goal, unbounded retry or automatic
restart is permitted. Do not pool cases into physical success rates or rankings.
The matrix is development evidence, not formal fault acceptance.

```bash
python3 scripts/run_mtc_gazebo_smoke.py \
  --output-dir artifacts/runs/native_lift_probe_NEW/normal \
  --native-services --require-clean-shutdown --observe-home-feedback \
  --grasp-candidate-policy shared_palm_v1 \
  --gripper-command-policy shared_hand_goals_v1 \
  --gripper-execution-policy shared_hand_execution_v1 \
  --verify-execution-scene --payload-contact-policy shared_payload_contacts_v1 \
  --native-lift-probe-policy native_measured_lift_probe_v1 --timeout-s 240
```

Use a new sibling directory and append `--native-probe-force-profile
probe_down_8n_v1` or `probe_down_16n_v1` for each fault. The compatibility flag
`--observe-home-feedback` is still required by the guarded capture interface;
fault captures use the independent stationarity observer instead of home grading.
Freeze source/build/model bindings and retain raw results, trace, scene guards,
open admission, actual disturbance lifecycle, independent feedback and cleanup.

## Software and Remaining Work

Current full regression: 2470 Python + 240 C++ = **2710 distinct passing cases**,
zero failures/skips in the repaired full run. Fifteen CTest wrappers are not
additional independent cases. Retain the initial focused fixture failure
(260 pass / 1 fail), the corrected focused runs (261 and 264 pass), and the first
full regression's standalone historical-verifier import failure (2467 pass /
3 fail). Its repair preserves single-file hash-bound historical replay and the
old status-code rejection. Initial WSL mount clock-skew warnings remain logged;
the final no-change CMake build review completed without those warnings.

Physical capture outcomes are not declared by these software tests. Full native
recovery still needs admitted retreat, refreshed candidate geometry, checked
reapproach, strict reclose, a new physical probe and safe task continuation.
Source-RPC faults, matched repeated cohorts, clean-environment reproduction and
all [v1.1.0 stable gates](releases/v1.1.0-acceptance.md) remain OPEN.
The next bilingual acceptance plan is required after a genuine stable release.

The first complete development matrix
retains three failed captures: normal physical placement passes but process
shutdown fails; both real fault console records report rollback, but received
terminal evidence is missing and independent exact pose representation rejects
their serialized rollback. Repair these issues at a new source boundary before
any repeat. No historical outcome, threshold or stable gate is changed.

## Source-Separated Repair Follow-up

Predeclare exactly one repeat of the same normal / 8 N / 16 N matrix at a new
clean source, in a new directory, after full regression. Keep the 240 s capture
deadline, wrench profiles, scene/model, nominal motion, controller waveform,
admission, physical, collision and freshness thresholds unchanged. Retain all
three new verdicts even after a failed child capture; never restart a missing
terminal capture or merge it with the original matrix.

The repairs preserve terminal DDS publication for the configured bounded hold,
stop executor work and destroy the native node before ROS context shutdown, and require
a PID-bound clean native child exit within ten seconds before parent signaling.
The collector uses the simulation clock for all sensor header-age checks.
Missing terminal evidence is reported separately from a promoted SUCCESS.

Declare `moveit_eigen_world_pose_projection_v1` for a rollback that records both
the original normalized admitted Pose and its tf2 `Pose -> Eigen Isometry -> Pose`
projection. Verify the projected scene Pose with exact component equality using
the installed read-only `recovery_admission_audit`. Bind its source, compiler,
object, build and installed executable identities before and after capture,
alongside the native task executable. Both original and projected values remain
in evidence; no epsilon, scene lock, gate relaxation or historical regrade is
introduced. This is a representation proof, not an additional physical sample
or native recovery continuation.

Repair regression, 2026-10-05: 2486 Python and 241 C++ cases pass (2727
distinct cases; fifteen CTest wrappers are not additional cases). Preserve
the initial focused C++ failure: invalid quaternion rejection correctly throws
the existing `std::runtime_error`, while the new test incorrectly expected
`std::invalid_argument`. Only that test expectation was corrected. The 207-case
focused Python run and full regression retain explicit checks that both original
fault captures remain rejected. Build clock-skew warnings remain recorded.
Runtime outcomes are still unproven by these software checks.

The separately frozen repair capture matrix
passes normal physical execution and both real failed-probe rollback checks.
Fault tasks/physics remain FAILED. Earlier failed captures remain unchanged;
native reapproach and continuation are still unimplemented.
