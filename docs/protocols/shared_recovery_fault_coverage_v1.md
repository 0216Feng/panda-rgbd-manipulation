[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_recovery_fault_coverage_v1.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](shared_recovery_fault_coverage_v1.zh-CN.md)

# Failed-Lift Fault Coverage Protocol v1

## Objective and Boundary

Predeclare a bounded diagnosis of physical fault triggering and optional measured
recovery before collecting new data. The previous source-bound 3 N, 0.3 s run
does not trigger a failed lift and remains a FAILED recovery diagnostic in the
integration archive.
It is not merged with this study. No recovery or stable acceptance gate is closed.

## Fixed Matrix

| Case | Fault profile | Force (world N) | Delay (sim s) | Duration (sim s) | Repetitions |
| --- | --- | --- | ---: | ---: | ---: |
| Normal control | none | none | none | none | 1 |
| Downward load | probe_down_8n_v1 | [0,0,-8] | 0.15 | 0.8 | 1 |
| Downward load | probe_down_16n_v1 | [0,0,-16] | 0.15 | 0.8 | 1 |

Run all three cases serially, including after failed child verdicts. Each starts
a fresh world. Freeze the source commit, study script, shared source manifest,
world bytes and private prediction Release build profile before collection.
Use RRTConnect, RGB-D, shared palm candidates, shared 35/24/35 mm finger goals,
strict shared execution/contact policies, and optional failed-lift recovery.
Keep the 0.10 kg object, friction, effort PID, controller waveform, scene geometry,
home state, camera, planning settings and all outcome/safety gates unchanged.
This is an amplitude/duration triggering probe, not parameter optimization until
passing, a reliability cohort, or a framework ranking.

## Measurements and Verdicts

The one-shot real Gazebo wrench triggers only on the first executing lift probe.
It never skips a hand goal or uses set-pose/fixed attachment to invent a fault.
Retain all ARMED/APPLIED/CLEARED events with exact selected profile, actual force,
simulation stamps and monotonic receipt clocks. Require positive ordered clocks
and a cleared pulse with duration within the declared value plus 0.1 sim s.
No arbitrary force or duration override is supported by this study.

Retain every measured physical probe, including successful nominal probes:
initial/current world poses, distinct receipt sequences, start/evaluation clocks,
15 mm threshold and raw delta. Freshness remains at most 150 ms receipt age;
headerless Pose is not assigned an invented acquisition timestamp.

Report these separate outcomes, without pooling them into one success rate:

- Injection validity: actual bounded wrench and complete lifecycle.
- Fault coverage: a measured first lift below 15 mm after that wrench; controller
  failure or missing/stale pose feedback is not substituted for a measured delta.
- Recovery effectiveness: verified release admission, atomic rollback, executed
  collision-checked retreat/reapproach, strict close goal and new successful probe.
- Full outcome: independent physical placement/uprightness, home feedback, source/
  build parity and every owned process exiting cleanly.

An injected case passes only if all required outcomes pass. An untriggered fault
remains FAILED even if manipulation completes. Unsafe admission or exhausted
bounded recovery remains FAILED; retain all measurements and original errors.
The normal case must pass the ordinary complete physical and lifecycle gates.

## Command and Next Decision

Build both packages in Release, run the full software regression, commit the
source and choose a new ignored directory:

```bash
python3 scripts/run_shared_recovery_fault_study.py \
  --output-dir artifacts/runs/shared_recovery_fault_coverage_NEW
```

The runner checkpoints all child verdicts and never auto-restarts a missing
terminal capture. Preserve source-separated original and normalized replay,
software XML/log hashes and a bilingual report. Inspect triggering, admission
and failure stages before deciding on the next independent protocol. Any later
fault profile or repair gets a new source/protocol identity, not regraded results.
Native recovery and repeated controlled safety/physical acceptance remain open.

## Source-Separated Repair Follow-up

The first complete matrix
retains a passing normal control and two genuine failed lifts. Both recovery
attempts fail before Apply because the scene builder reads a future nominal
placement destination. Predeclare one repeat of the same three cases after
repairing that field-selection order. Keep all profiles, repetitions, physical
and controller settings, budgets and thresholds unchanged. Freeze a new clean
commit before capture, use a new output directory, and retain both matrices
separately without pooling success rates or regrading the old failures.
