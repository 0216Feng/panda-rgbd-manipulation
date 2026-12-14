[English](legacy_bridge_terminal_audit.md) | [简体中文](legacy_bridge_terminal_audit.zh-CN.md)

# Bridge Consumer Contract And Terminal Audit

The initial continuation bridge incorrectly required `model_inputs.json` for
both backends. The unchanged native producer emits that runtime-model sidecar;
the unchanged Python producer does not. A completed Python capture can therefore
pass its physical, home and strict-shutdown checks, then make the consumer halt
before recording its terminal verdict. This is a consumer contract defect, not
evidence that the gripper failed or permission to repeat the physical trial.

## Corrected Contract

- Native still requires its sidecar and exact registered collision mesh map.
  A missing or contradictory native sidecar is not accepted.
- Python rechecks the registered package mesh bytes. If a model sidecar is
  present, it must also match. The verdict explicitly labels this as package
  asset checking, **not Python runtime-model sidecar observation**. No missing
  producer file is fabricated. Normal bridge admission already checks registered
  meshes before and after collection; model generation/execution source and
  compiled runtime must still match the legacy registration.
- All existing source, snapshot, world, controller, physical, home, budget and
  cleanup checks remain. Numerical acceptance limits are unchanged.

The native recorded verdict format is unchanged, so a sealed native continuation
can be replayed byte-for-byte. Historical captures use mandatory coverage from
their actual Git tree plus all declared manifest hashes, not newly added audit
modules that did not exist when they ran. Current execution equivalence is
independently verified; this is not permission to omit historical execution files.

## Read-Only Diagnosis

In a sourced Ubuntu/WSL terminal:

```bash
python3 scripts/audit_legacy_bridge_terminal.py \
  --session-dir artifacts/runs/legacy_bridge_continuation_20261028 \
  --output-dir artifacts/runs/bridge_terminal_audit_20261028
```

The output must be a new, separate ignored directory. It cannot overlap the
parent, original cohort, qualification or pause evidence. The command has no
execution, import or resume option. It requires the precise Python missing-model
consumer halt, retained producer `SUCCESS`, durable exit 0, ordinary cleanup,
no live writer, and a valid ledger. It replays the legacy qualification/results,
checks sealed continuation verdict equality, and independently grades the known
terminal capture. The entire parent inventory must be unchanged on exit.

`audit.json` records the audit source/dirty state and source hashes, original
execution commit, terminal verdict, complete parent inventory, current process
visibility and explicit retrospective scope. Unknown ownership cannot produce a
passing audit. A dirty audit is diagnostic software evidence, not a frozen-source
recovery qualification. Exit 0 means the read-only audit passed, not that the
parent became resumable or a release gate passed.

## Recovery Boundary

The original HALTED ledger remains HALTED; its active marker is historical after
the stopped collector exits. Neither this repair nor a passing audit authorizes
overwriting an event, calling the task a user interruption, retrying its known
terminal result, or resuming a HALTED session. Original failures stay counted.

Next is a separately declared, tested metadata-recovery import: preserve the
entire parent, replay every sealed record and the known terminal without a new
physical attempt, verify equivalent execution/runtime, and continue only original
UNRUN slots in a new ledger. That migration is **not implemented by this audit**.
The 60-slot denominator and retained interrupted attempt must remain visible;
old v1, bridge completion and stable-release gates are not awarded retroactively.

The separately implemented [known-terminal recovery entry](known_terminal_recovery.md)
performs its own admission and new-ledger import. It does not change this audit's
read-only authority or make its exit code an execution authorization.
