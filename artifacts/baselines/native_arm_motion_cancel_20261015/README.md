[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](README.zh-CN.md)

# Native/Python Arm Stop Development Matrix

| Cohort | Case | Capture | Task | Physics | Stop | Clean exits |
| --- | --- | --- | --- | --- | --- | --- |
| initial | native_probe | FAILED | FAILED | FAILED | FAILED | 18/18 |
| initial | python_probe | SUCCESS | FAILED | FAILED | SUCCESS | 23/23 |
| initial | native_normal | SUCCESS | SUCCESS | SUCCESS | n/a | 19/19 |
| initial | python_normal | SUCCESS | SUCCESS | SUCCESS | n/a | 24/24 |
| repair | native_probe | SUCCESS | FAILED | FAILED | SUCCESS | 18/18 |
| repair | python_probe | SUCCESS | FAILED | FAILED | SUCCESS | 23/23 |
| repair | native_normal | SUCCESS | SUCCESS | SUCCESS | n/a | 19/19 |
| repair | python_normal | SUCCESS | SUCCESS | SUCCESS | n/a | 24/24 |

Initial source 06c40d7 retains its native probe FAILED: cancellation was confirmed,
but its reader contradicted the controlled historical RGB-D source by requiring a
fresh-detection flag. It is not regraded. The separate repaired efacc0f matrix passes
all four capture audits: one cancel/independent finite stop per backend and one
normal physical/home/clean-exit pick each. Both probe tasks/physics remain FAILED,
never successful picks. C++ producer and installed capability bytes are unchanged
across this source-guard repair and all eight captures; no physical limit changed.

Latest distinct software count: 3540 (3211 Python + 329 C++); initial count 3536.
Do not add focused/earlier runs, other cohorts or 22 CTest wrappers. Retain two
initial focused failures, one boundary failure and its thread-shutdown warning;
corrected full runs have no warning summary. The post-terminal pre-repair snapshot
is retained; no exact first-focused snapshot is claimed. Source snapshots are
compressed to avoid accidental test/package discovery under curated artifacts.

Both repaired probes acknowledge the owned UUID and reach CANCELED/PREEMPTED.
Native observed acknowledgement/terminal times are 0.010246/0.040300 s; Python
0.000989/0.021051 s. These are observer timings: native polls at 10 ms, Python uses
callbacks, and stage/search policies differ. They are not network latency or a
framework ranking. Independent windows are 1.000575/1.043369 s under unchanged
age, span, arm/finger speed and displacement gates. Native wait exclusion ends
with a failed operation; Python records original transport completion. Preserve
these different scopes. Native deferred whole-task validation is not promoted.

Frozen per-source readers replay original verdicts without current-code fallback.
Raw, normalized-uncompressed and archive SHA-256 identities are separate. Paths/
hostnames are sanitized; logs and large JSON are compressed. See summary.csv/json,
source_bindings.json, original_identities.json, replay_checks.json, retention_scope.json
and per-cohort software validation. All Stop acknowledgements/owned exits remain.

This is small development qualification, not formal fault/reliability acceptance,
physical 60 s timeout, late/denied faults, foreign TEM arbitration, continuous stop/
contact proof or hardware certification. Larger fixed/random/obstacle cohorts,
OMPL ablation, clean reproduction and stable v1.1.0/M2 gates remain OPEN. See the
[native protocol](../../../docs/native_arm_motion_cancellation.md) and
[execution differences](../../../docs/execution_policy_inventory.md).
