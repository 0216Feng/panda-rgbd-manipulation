[English](native_refresh_diagnostic.md) | [简体中文](native_refresh_diagnostic.zh-CN.md)

# Native Refresh Physical Diagnostic

`run_native_refresh_diagnostic.py` preregisters exactly three new action-free RGB-D
sources and three Native tasks: positive-Y barrier repetitions 1–3, original target
and obstacle geometry, goal (0.50,-0.30,0.041), reset-v4 plus explicit refresh v1.
It is development branch coverage, not a qualification or success-rate cohort.
Source/session policies are `native_refresh_diagnostic_source_v1` and
`native_refresh_diagnostic_session_v1`. Purpose-bound diagnostic images cannot be
borrowed by the old qualification. All sources pass and freeze before any task.

With ROS/installed workspace loaded and clean committed source:

```bash
python3 scripts/run_native_refresh_diagnostic.py \
  --output-dir artifacts/runs/native_refresh_diagnostic
python3 scripts/run_native_refresh_diagnostic.py \
  --output-dir artifacts/runs/native_refresh_diagnostic --resume --execute
```

The first command only freezes a plan. Status/pause/resume use `--status`, `--pause`,
`--pause-now`, `--resume --execute` with the same directory; choose new outer logs.
Source, binary/runtime, inputs, event chain and retained files are rechecked.
Interrupted attempts are bounded and retained; recorded failures never rerun.
Source/integrity/controller faults HALT rather than adding replacement trials.

Readers explicitly admit only the named Native refresh diagnostic with the same
goal/profile/world/runtime. Every standard physical, contact, geometry, numeric,
home, budget and strict shutdown gate remains active; accepted and rejected
transactions are replayed. Old fixed/goal readers still refuse this mode.

Normal task success with count 0 is not refresh coverage. A verified branch requires
full-task independent success and exactly one validated refresh; failed tasks with
count 1 are not verified. Missing/malformed terminal counts remain unknown failed
evidence, never zero-imputed. All three planned slots remain in the report. If the
bounded matrix does not verify the branch, report unverified; never extend until
pass. No injected forces, fabricated poses or timestamps are used to obtain coverage.

Exit 0 for a completed diagnostic requires at least one independently verified
refresh and all planned slots recorded; it does not mean all tasks passed. Exit 1
means completed but unverified or HALTED, 75 PAUSED, 2 refused admission. Plan/query
commands can exit 0 without any physics. Neither result awards qualification or
stable v1.1 acceptance. Fresh versioned qualification is a separate subsequent step.

The [separate controlled simulator stress protocol](native_refresh_stress.md) is an
explicit intervention, not an extension or relabelling of this natural matrix.
