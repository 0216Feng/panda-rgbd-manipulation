[English](paired-arm-stop.md) | [简体中文](paired-arm-stop.zh-CN.md)

# Paired simulated arm stop

This readiness diagnostic acquires one new RGB-D input at `fixed.nominal.01`, then runs the native and Python probes in independent, identical Gazebo worlds. The SDK sensor library selection is serialized/absolute and is checked before and during both captures.

```bash
python3 scripts/diagnostics/run_paired_arm_stop.py artifacts/runs/arm_stop_pair_example
python3 scripts/diagnostics/run_paired_arm_stop.py artifacts/runs/arm_stop_pair_example --execute
python3 scripts/diagnostics/run_paired_arm_stop.py artifacts/runs/arm_stop_pair_example --audit
```

The probe cancels only its own acknowledged moving arm goal. Existing motion, deadline, stationary feedback, state admission and shutdown checks stay unchanged. The audit requires both task and physical verdicts to remain FAILED, together with an independently observed stop and a clean supervised collector exit. Preserve failures; a collector with unverified shutdown cannot be replaced or continued. This pair awards **zero formal stop slots**, has no hardware E-stop claim, and does not establish the 10/10-per-backend release gate.

The first same-world run failed the Python observer: its first feedback header was ahead of the local simulation clock, even though goal cancellation and strict shutdown passed. The candidate observer retains those invalid entry samples separately. It requires a newly received, strictly advancing and nonfuture sample before starting a full second of observation, within the original two-second terminal deadline. Invalid feedback inside that second still fails. This is clock admission for read-only evidence, not a controller retry or a wider speed/age threshold.

## Formal session, after qualification

```bash
S=scripts/run_moving_stop_regression.py
Q=artifacts/runs/stop_qualification
C=artifacts/runs/stop_cohort
O=artifacts/runs/qualified_obstacles_same_source
python3 "$S" --output-dir "$Q" --mode qualification --execute
python3 "$S" --output-dir "$C" --mode cohort --qualification-dir "$Q" --obstacle-qualification-dir "$O"
python3 "$S" --output-dir "$C" --resume --execute
```

`O` is the separately completed, independently replayable 6/6 obstacle qualification on the same source and runtime. The stop qualifier is one new RGB-D input with two stop tasks. A formal run acquires ten new inputs for twenty paired tasks: both backends must reach 10/10 with verified cleanup. Qualification inputs and ordinary fixed-grasp acquisitions cannot satisfy stop source bindings. Pause at a slot boundary with `--pause`; observe the journal with `--status`. An unexpected interruption requires the original run directory and, when needed, `--acknowledge-interruption "reason"`; a recorded failure cannot be replaced.
