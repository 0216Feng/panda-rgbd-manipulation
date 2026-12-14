[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](source_acquisition_exceptions.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](source_acquisition_exceptions.zh-CN.md)

# Source Acquisition Exception Provenance

A newly captured errno 61 stack
identifies `read_startup_log` / `Path.read_text()` / `f.read()` on the actively
appended Windows-mounted log. This localizes the operation, not the underlying
filesystem cause or a repair. The source stays FAILED and native diagnostic UNRUN.

Recorded normal-collector observations and fresh qualification:
source 3abcb31, Python 3579 pass. Six action-free observations and a separate
three-source/six-task development qualification all complete. Probe inputs are
not reused. Real exception lists remain empty; original errno 61 root cause or
repair is not established. Formal random and stable acceptance remain OPEN.

The incomplete changed-world qualification
retains a source `OSError: [Errno 61] No data available`. Its subsequent missing
snapshot is only a symptom. Three external-observer diagnostics do not reproduce
the error or establish a filesystem/ROS/geometry cause or a repair.

`source_acquisition_exception_provenance_v1` adds failure evidence to the normal
collector without changing its deadline, accepted observations or retry policy.
Configuration declares the policy. Results retain `acquisition_exceptions`, an
empty list on an exception-free capture. Each caught exception contains:

- The active operation and original exception type/message.
- `errno`, `filename` and `filename2` when provided by the exception.
- The original Python traceback, including chained causes, and elapsed capture time.
- `retries_added: 0` and an explicit coverage boundary.

An empty list is not SUCCESS: ordinary failed gates, such as changed runtime
files, still retain their original errors and FAILED outcome without an exception.

Operations distinguish ROS spin/callbacks, observation pairing, startup/final
initialization log reads, publisher graph query, launch polling, motion-log read,
snapshot construction/validation/write, and owned SDK observation/write. A spin
record identifies the enclosing dispatch; its traceback is needed to locate a
failing callback or lower-level operation. Python tracebacks are not native stacks.

The existing inner snapshot-validation rejection and outer acquisition rejection
still append their original errors. If both validation and SDK observation fail,
both exception records remain, in order. Healthy Stop/launch cleanup or an already
observed SDK cannot turn a failed acquisition into SUCCESS. Records are added to
the result after existing cleanup; no new file write or retry is inserted in the
acquisition exception handler. Successful iterations add only operation labels.

This policy covers exceptions already handled inside the acquisition `try` block.
It does **not** claim complete preflight/setup, shutdown or final-result-write
exception coverage. It is observability, not a fix for the original intermittent
failure. Original 120 s acquisition, ten observations, freshness/calibration,
no-task activity, SDK map/file identity and strict Stop/owned cleanup remain.
No debugger, extra motion command, tolerance relaxation or trial replacement is added.

Offline unit fixtures inject spin, startup-log, publisher query, snapshot-write,
SDK-read, SDK-write and validation failures. They check type/errno/path/traceback,
cause chaining, original error retention, one launch/no retry and cleanup ordering,
including multiple errors. Their mocked messages/SDK are never physical samples
or visual-lineage qualification. The production visual validator is unchanged.

Next collect source-bound observations with this policy. A successful new capture
has an empty exception list; it does not retroactively repair the old failure.
Any newly observed failure must retain its exact operation and traceback before
choosing a behavioral fix. Wider random/obstacle, safety and stable gates remain OPEN.

The [six-observation probe](protocols/source_exception_probe_v1.json) declares two
action-free acquisitions in each original first-repetition Y stratum, in fixed
order, on one clean source. It uses the normal collector, no external observer,
unchanged 120 s acquisition and no replacement/retry. Every failed observation
stays recorded; missing owned cleanup halts the remainder. None of these inputs
qualify a task or replace the earlier failed sequence. Even six successes cannot
establish the original root cause or a repair.
