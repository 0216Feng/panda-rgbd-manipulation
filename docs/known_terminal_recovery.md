[English](known_terminal_recovery.md) | [简体中文](known_terminal_recovery.zh-CN.md)

# Known-Terminal Recovery Into A New Ledger

This is a narrowly scoped metadata recovery for the
[Python model-sidecar consumer defect](legacy_bridge_terminal_audit.md). It never
unhalts, overwrites or dispatches the original parent. It is not a general escape
from integrity/controller faults, a trajectory checkpoint or hardware stop logic.

## Admission

The stopped parent must contain exactly 25 sealed records, the known Python
terminal in slot 26, and 34 original UNRUN slots. The precise consumer exception,
producer SUCCESS, exit 0 and ordinary cleanup must match. All sealed records
retain their verdicts, including the original failure and interrupted attempt.
Native model-sidecar requirements remain; Python package-asset checking remains
explicitly different from native runtime-model observation.

Both the saved clean-source audit and a fresh independent replay are required.
Audit implementation hashes must match their Git blobs and current files; all
nonvolatile audit fields must agree. Registered execution/grading files, package
meshes, compiled runtime, frozen inputs and existing numerical limits must match.
The fresh audit must bind the actual new execution commit. Unknown process
ownership, dirty source, changed data or unrelated HALTED causes refuse admission.

The new plan retains both audits, the original parent plan/event chain and their
source identities. Import copies the complete parent byte-for-byte under
`parent/`, verifies its inventory while holding the original writer lock, and
records one explicit import event in the **new** ledger. The copied parent has
a read-only decoder; write/control/dispatch methods are disabled, and ordinary
v1/v2/bridge readers cannot execute it under a directory alias.

## Run

Commit the source, then use a sourced Ubuntu/WSL terminal. This command imports
data only; omitting `--import-data` performs admission without copying or running:

```bash
python3 scripts/run_known_terminal_recovery.py \
  --parent-dir artifacts/runs/legacy_bridge_continuation_20261028 \
  --audit-file artifacts/runs/bridge_terminal_audit_clean_20261028/audit.json \
  --output-dir artifacts/runs/known_terminal_recovered_20261028 --import-data
```

Use a new ignored output directory separate from the parent, audit, original
cohort/qualification and pause evidence. Existing directories are never overwritten.
Failed partial imports are non-dispatchable; investigate without repairing their
files into admission or replacing recorded outcomes.

Execution requires a separate call:

```bash
python3 scripts/run_known_terminal_recovery.py \
  --output-dir artifacts/runs/known_terminal_recovered_20261028 --resume --execute
```

Before dispatch, copied sources, qualification, sealed continuation records and
the known terminal are independently replayed. Actual clean source/runtime,
parent inventory, current attempts, lineage and event chain are rechecked.
The original producer command/profile is preserved; only the same verified
input-commit metadata adapter is used. New captures record their actual execution
commit while snapshots keep their original input-capture commit.

From another sourced terminal, use the same script and directory with `--pause`
for a recommended boundary pause, `--pause-now` to cancel the owned collector,
or `--status` to inspect state and the real writer lock. Resume with the same
source/runtime. Existing v2 bounded cleanup/crash-acknowledgement rules still
apply. Exit 75 means PAUSED, not success. No simulator memory is restored.

## Accounting

Immediately after import: 30 imported sources, 26 recorded task slots and 27
task attempts, including the retained interruption. Reports separate 24 original
records, one sealed continuation and one known-terminal readback recovery. Task
26 has no additional physical attempt. The next task is the first original
UNRUN slot, not a failed or previously completed task.

The remaining 34 slots use new attempt directories. If completed without further
interruptions, the ledger has 60 slots and 61 attempts. Original 27/30 per-backend
and 9/10 per-stratum limits are unchanged. `PASS_RECOVERED_BRIDGE` and
`recovered_bridge_gate_passed` are distinct; old v1, ordinary v2 and stable-release
gates are not awarded. The parent stays HALTED. Retrospective intervention and
mixed execution commits remain visible: no unbiased censoring, live reacquisition,
causal framework ranking or real-robot reliability is claimed.
