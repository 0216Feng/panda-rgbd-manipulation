[English](native_refresh_stress.md) | [简体中文](native_refresh_stress.zh-CN.md)

# Controlled Simulator Refresh Stress

This is a **new induced-intervention protocol**, not an extension of the completed
three-trial natural diagnostic at 74404ef. It uses three new positive-Y RGB-D
sources and three Native tasks, with fixed world-Y torques 0.005/0.010/0.015 N*m,
each for 50 ms after a 10 ms simulation-clock delay. Force is zero. Target and
clear topics are restricted to the simulator's `target_cube` wrench bridge.
Goals, scene, 2 mm/1 degree, robot anchors and original 40-second ledger stay intact.

The injector accepts only a fresh first `native_calibration_suffix` checkpoint:
held phase, refresh enabled, model not applied. It acts once, ignores transaction 2,
and requests clear after duration, wall deadline, clock rollback or shutdown.
Wall checks are software deadlines, **not hard-real-time guarantees**. Late,
incomplete or aborted exposures fail replay rather than becoming valid stimuli.

Native publishes the exact checkpoint in its terminal as well as the progress
topic. Independent readers bind the pulse to that checkpoint, replay fixed torque,
force, target, timing, provenance and clearance lifecycle, then all ordinary
measurement/model/refresh/budget/command/physics/home/shutdown checks. Publishing
an `APPLIED` event proves only a command, not angular motion or successful refresh.
No observations or clocks are rewritten. Old readers and natural diagnostics
refuse the new purpose/scope.

```bash
python3 scripts/run_native_refresh_stress_diagnostic.py \
  --output-dir artifacts/runs/native_refresh_stress
python3 scripts/run_native_refresh_stress_diagnostic.py \
  --output-dir artifacts/runs/native_refresh_stress --resume --execute
```

Use clean committed source/registered runtime. The first command is plan-only;
pause/status/resume use this entry with the same flags as the natural diagnostic.
All sources freeze first; no trial replacements or extension-until-pass. count=0
or count=1 with a failed task does not verify the recovery branch. A completed
matrix without verified refresh exits 1 even if ordinary tasks succeeded. Any
successful induced recovery is **not** natural reliability, qualification,
hardware safety or stable-release acceptance. Preserve all earlier failures and
the natural unexercised diagnostic without relabelling them.

Use the [read-only response diagnostic](calibration_response_diagnostic.md) to
inspect retained parent-frame rotation axes, phase-specific samples, and gaps.
It does not change this protocol, replay its trials, or award a recovery result.
