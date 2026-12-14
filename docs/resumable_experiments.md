[English](resumable_experiments.md) | [简体中文](resumable_experiments.zh-CN.md)

# Resumable Random Experiments

New fixed/obstacle declarations have a [separate resumable entry point](prospective_scene_suites.md).
They do not import or overwrite completed random cohorts.

The opt-in `run_resumable_random_regression.py` adds task-level pause/resume.
It does not restore simulator memory or continue a partly executed trajectory.
Every attempt still starts a fresh world. Existing v1 runners, manifests and
release gates are unchanged. This entry currently covers random qualification
and random cohorts, not every benchmark script.

## Start And Pause

Run in Ubuntu/WSL with the usual ROS and workspace overlays sourced. Commit the
source first: a dirty tree, changed commit or changed runtime refuses execution.
Omitting `--execute` creates an immutable plan without launching ROS.

```bash
python3 scripts/run_resumable_random_regression.py \
  --mode qualification --execute \
  --output-dir artifacts/runs/resumable_qualification
```

From another sourced terminal, request the recommended boundary pause:

```bash
python3 scripts/run_resumable_random_regression.py \
  --output-dir artifacts/runs/resumable_qualification \
  --pause --reason "user break"
```

The current attempt finishes, including grading and cleanup. No next attempt is
started. Ctrl+C/SIGTERM received by the supervisor requests this same boundary
pause; it does not immediately kill the collector or its independently grouped
ROS launch. A boundary pause may take several minutes.

Pause requests are checked again after metadata preflight, before dispatch. If
the supervisor's pause signal interrupts a read-only metadata subprocess, that
query can be repeated once with a METADATA_RECHECK event; it is not a trial retry.
`--status` reports the actual writer lock separately from historical RUNNING.

To cancel the current trial instead of waiting for normal completion, replace
`--pause` with `--pause-now`. This is orchestration cancellation, not a robot emergency stop. The supervisor
signals only the owned collector, allows up to 45 s for its normal finally
cleanup, then uses bounded, identity-checked escalation if necessary. Forced
cleanup HALTs the session: it cannot qualify as an ordinary pause or successful
safety test. No hardware safety or hard real-time cancellation is claimed.

```bash
python3 scripts/run_resumable_random_regression.py \
  --output-dir artifacts/runs/resumable_qualification --status
python3 scripts/run_resumable_random_regression.py \
  --output-dir artifacts/runs/resumable_qualification --resume --execute
```

Resume rechecks the exact commit/runtime, plan, frozen corpus, completed and
interrupted attempt inventories, supervisor logs, acknowledged control requests
and event chain. An OS file lock rejects a second dispatcher, and the directory
is bound into the plan identity so copying a session cannot bypass the lock. Completed slots,
including FAILED slots, are never re-executed. Modes/profiles/qualification cannot
be changed with resume. Pending sources are acquired before any task dispatch;
already completed sources are not reacquired.

## Interruption Accounting

- States include UNRUN, RUNNING, RECORDED and USER_INTERRUPTED; session states
  include READY, RUNNING, PAUSED, HALTED and COMPLETED.
- Recorded success/failure is final. An immediate cancellation without a known
  producer terminal result retains a USER_INTERRUPTED attempt and all its files.
- At most one interrupted retry per slot is declared at plan creation. An
  explicit resume uses `attempt_002`, never overwriting `attempt_001`. A second
  interruption exhausts that slot's retry allowance; it is not silently failed
  or dropped from the planned denominator.
- If a terminal producer result already exists, it is graded rather than hidden
  as an interruption. Missing durable collector-exit/cleanup evidence during
  crash recovery fails closed. Integrity/controller/source faults HALT, and
  HALTED sessions cannot be resumed to replace the failure.
- Unexpected supervisor death leaves RUNNING visible. After confirming all
  session-tagged processes have stopped, recovery requires both `--resume
  --execute` and `--acknowledge-interruption "reason"`. No automatic crash retry.
- Reports distinguish fixed task slots, source attempts, task attempts and retain all
  interruptions. Manual interruptions can depend on observed behavior: the
  protocol does not promise statistically unbiased censoring or pretend the
  resumed dataset was uninterrupted.

## Cohort And Evidence

After a completed same-source v2 qualification, declare a new v2 cohort:

```bash
python3 scripts/run_resumable_random_regression.py \
  --mode cohort --execute \
  --qualification-dir artifacts/runs/resumable_qualification \
  --output-dir artifacts/runs/resumable_cohort
```

Qualification is replayed, not accepted from a green summary. The 30-source /
60-task order and the existing 27/30 per-backend and 9/10 per-stratum limits are
unchanged. The v1 acquisition plan is used only as a scene, input-binding and
numerical-limit template. V2 owns the orchestration semantics. `PASS_V2` and
`resumable_v2_gate_passed` are explicitly separate from the old v1 gate;
`formal_random_gate_passed`, `old_v1_gate_awarded` and stable acceptance remain
false. Stable-release adoption of v2 is a separate acceptance decision.

`events/*.json` is an atomically published, hash-chained log. `status.json` is
only a replaceable derived view. Per-attempt manifests cover captured files and
supervisor sidecars; the corpus freezes before tasks. This detects accidental
changes, not malicious rewriting by an administrator with full filesystem access.

Collectors inherit a unique session tag. Cleanup uses PID birth identity and
Linux pidfds, not a blanket `pkill`. Some preexisting same-user system processes
are opaque: their birth identities are recorded before first dispatch and are
the only exclusions. A new opaque process in the same boot refuses ownership
verification; a verified kernel reboot permits a new baseline. Process isolation
tests are not proof of physical manipulator stop behavior.

## Existing Interrupted V1 Cohort

```bash
python3 scripts/run_resumable_random_regression.py \
  --inspect-legacy artifacts/runs/normal_reset_v4_cohort_observed_20261025
```

This is a read-only audit, never an implicit import or ROS dispatch. The retained
24 results (23 successes, one failure), one user-interrupted slot and 35 UNRUN
slots remain unchanged. This implementation does not turn that v1 dataset into
a completed v2 qualification or silently combine old and new commits. Reusing
it for actual continuation uses the separate, explicit
[legacy bridge protocol](legacy_experiment_bridge.md), with old/new execution
identities and results kept distinct; new v2 sessions can pause/resume directly.

Exit codes: 0 for plan/status or a completed passing session, 75 for PAUSED,
1 for a completed failing session or a gate halt, and 2 for refused admission.
Do not chain subsequent experiments after code 75 as though the run passed.
