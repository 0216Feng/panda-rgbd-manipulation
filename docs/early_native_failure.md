[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](early_native_failure.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](early_native_failure.zh-CN.md)

# Owned Pre-Command Native Failure Collection

Runtime verification, audited 2026-10-24:
the source-1819e62 matching-label diagnostic completes collection in 14.67 s,
retaining FAILED, nonzero native exit and zero controller clients/commands.
SDK Stop and owned-group cleanup pass. An earlier incompatible `python3` label
does not trigger early collection and retains its 240.17 s wait. Separate normal
qualification passes six physical tasks; neither failure fixture counts as a pick.

First source-bound diagnostic:
Python 3678 pass, but the fresh source fails before native dispatch. The retained
errno 61 stack points to concurrent startup-log `Path.read_text()` / `f.read()`
on the Windows-mounted repository. That first attempt has no actual early-native
timing evidence; the later Linux-native logging candidate supplies the new verification.

The retained random failure
publishes FAILED before planning or any controller client, then exits nonzero.
Without downstream physical evidence the old collector waits to the 240 s outer
bound. The [precision repair](controlled_target_precision.md) fixes its numeric
cause, not that collection delay.

`owned_precommand_terminal_failure_v1` permits early collection only when a
received FAILED topic payload exactly matches one JSON report under the unique
owned native launch label, and the corresponding started PID has one recorded
nonzero exit. Require manipulation execution requested, execution not performed,
empty stage/history/event lists, empty execution stage and integer-zero arm/hand
client creation counts. Any action-goal/trajectory command marker prevents it.
Contradictory clean exit, duplicate ownership/report/exit, changed PID/payload,
malformed or nonfinite JSON cannot trigger the shortcut.

The main loop checks only after a FAILED topic, so normal successful iterations
do not add log polling. It does not recover missing topic payloads from logs.
Debugger, cancellation, source/force and computation-fault probes retain the
original observation path. Any issued client/command, active-motion or uncertain
case retains the original home/stop/physical observation requirements.

The receipt records policy, exact role/label/PIDs/exit code, payload digest,
failure reason and monotonic observation time. It is not a synthetic terminal,
physical stop, clean exit or success. The original result/errors remain FAILED;
missing physical/home evidence remains missing. Existing native-exit observation,
SDK Stop, bounded launch/group cleanup and shutdown health still run and can fail.
No retries, planning/physical tolerance or original deadline change.

Offline fixtures replay the actual old failure and reject all unowned, active,
ambiguous, successful and excluded-mode cases. They are not physical trials.
Actual diagnostic verification must retain a nonzero native failure and the
failure's cleanup evidence, not promote the fixture to qualification or count it
as a successful pick. Fresh normal qualification and the full random cohort are
still required. Wider, OMPL, reproduction and stable gates remain OPEN.
