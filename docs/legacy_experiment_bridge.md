[English](legacy_experiment_bridge.md) | [简体中文](legacy_experiment_bridge.zh-CN.md)

# Continuing The Interrupted V1 Cohort

This optional migration is separate from ordinary [v2 pause/resume](resumable_experiments.md).
It does not rewrite v1 or award its unfinished formal gate. The audited original
cohort has 30 frozen RGB-D sources, 24 recorded tasks (23 passes, one failure),
one explicitly user-interrupted task and 35 UNRUN tasks. The failed task remains
failed. The partial interrupted capture never receives a clean-exit verdict.

## Admission And Provenance

The bridge copies the entire cohort, its prior qualification and explicit pause
checkpoint into a **new** ignored directory. Import is not execution. It checks:

- Every original file matches the pause inventory; all old verdicts are replayed,
  including the failure and the prior three-source/six-task qualification.
- Historical source manifests match the original Git tree, not today's expanded
  metadata-tool coverage. Every registered execution file and the three original
  grading scripts must still match the old bytes. Current collision mesh files
  must match the original package-URI hashes.
- Compiled runtime and registered dependency/sensor identities must match. Only
  the top-level execution commit and clean-tree field are excluded from the
  old/new runtime equivalence comparison; the new runtime itself is then frozen.
- Each continuation rechecks the actual clean execution commit, runtime, code,
  copied evidence, collision assets, source inputs, event chain and writer lock.

New captures record the **actual new execution commit**. Their frozen snapshots
retain the **original input-capture commit**. A scoped adapter calls the original
task-input predicate with that verified input commit; snapshot/world bytes and
physical planner/controller logic are not edited. Per-attempt lineage records
both commits and is sealed with the supervision evidence. Frozen-input replay
is not a new live perception acquisition. Registered equivalence does not prove
identical OS/GPU scheduling, bitwise physics outcomes or absence of every
unregistered environmental difference.

## Commands

Use a sourced Ubuntu/WSL terminal. Commit the bridge software first. Audit only:

```bash
python3 scripts/run_legacy_random_bridge.py \
  --legacy-dir artifacts/runs/normal_reset_v4_cohort_observed_20261025 \
  --qualification-dir artifacts/runs/normal_reset_v4_qualification_observed_20261025 \
  --pause-checkpoint artifacts/runs/user_pause_20261025
```

Add `--import-data --output-dir artifacts/runs/legacy_bridge_continuation` to
that command to copy and freeze a new bridge. It refuses existing directories
and dirty source. A failed partial import is non-dispatchable; do not edit it
into admission or overwrite it. Investigate and use a new directory.

Only a separate explicit invocation starts physical simulation:

```bash
python3 scripts/run_legacy_random_bridge.py \
  --output-dir artifacts/runs/legacy_bridge_continuation --resume --execute
```

From another terminal, use the same script and directory with `--pause` to
finish the current task and stop at its boundary; `--pause-now` cancels the owned
collector with bounded cleanup. `--status` probes the real writer lock. These
controls and crash acknowledgements follow the v2 workflow, not trajectory-level
resumption or hardware emergency-stop semantics. Exit code 75 means PAUSED,
not a passing gate. Source/runtime changes refuse continuation.

## Accounting And Limits

The imported interrupted task is attempted in `attempt_002`; its original
partial directory is retained. All 24 recorded tasks are skipped, never retried.
After that task, the next dispatch is the first original UNRUN slot. At most one
interrupted retry per slot is allowed. Known terminal failures, integrity faults
and controller faults cannot be hidden as interruptions or replaced by retries.

If fully completed without further interruptions, this bridge has 60 fixed task
slots and 61 task attempts: 24 imported records, 36 new records, and one retained
interrupted attempt. Source acquisitions remain 30 imported / zero new. Original
27/30 per-backend and 9/10 per-stratum limits are unchanged. Reports separate
imported/new counts and use `PASS_BRIDGE` / `bridge_aggregate_gate_passed`.
`old_v1_gate_awarded`, `formal_random_gate_passed` and `resumable_v2_gate_passed`
remain false. Stable-release adoption requires a separate acceptance decision.
User interruption can be outcome-dependent; no unbiased censoring or causal
Python/native framework ranking is claimed.

Implementation tests with synthetic fixtures prove ledger/adapter behavior only.
A real one-task bridge smoke and independent readback are required before a
long continuation; neither a software pass nor copying 24 rows proves physical
success or a complete release gate.

The subsequent Python continuation exposed a
[consumer model-sidecar contract defect](legacy_bridge_terminal_audit.md).
Its read-only terminal audit never resumes a HALTED parent or repeats a known
terminal physical attempt. Keep that limitation separate from ordinary pause/resume.
