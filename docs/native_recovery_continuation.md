[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_recovery_continuation.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](native_recovery_continuation.zh-CN.md)

# Native Failed-Lift Recovery Continuation

Development integration, not stable acceptance. The default remains
`native_recovery_policy:=none`; the existing no-retry probe/rollback protocol
and all historical verdicts remain unchanged. Opt in with
`native_recovery_policy:=native_failed_lift_recovery_v1`, alongside the guarded
shared contact, palm, hand waveform and measured-probe policies.

Only a measured lift below 15 mm after strict successful controller execution
can initiate recovery. Controller failures, missing feedback, unknown stop,
collision rejection, stale observations and failed rollback cannot initiate
another motion or become SUCCESS. At most one recovery attempt is permitted.

The sequence is strict opening, supported-object admission, acknowledged world
rollback, an independent one-second stationary window with checkpoint-bound
acknowledgement, refreshed supported-object admission, an unmasked READY_WORLD
50 mm Cartesian retreat, fresh measured nine-joint seed, a newly created MTC
task, checked approach/reclose, a new 30 mm physical probe, then fully audited
lift/transfer/place/release/retreat/home. A second failed probe is opened and
rolled back, then terminates FAILED without a third attempt.

Native feedback is independently checked throughout a 1.3-2 s bounded stationary
wait. No acknowledgement or moving/stale feedback prevents retreat. The
collector acknowledges only a passing raw stationary report; the native
acknowledgement parser checks transport identity, not the entire raw report.
Capture verification independently checks that full report again. Pose and
contact support admission retains its existing three-second post-open bound.

Retreat uses step 5 mm, fraction 1.0, fixed translation 50 mm, unchanged dense
joint/finger bounds and collision sampling, unchanged TOTG/rest/start/end
checks, strict controller terminals and scene readback. The global 64-readback
limit spans all attempt contexts; resetting local sequence numbers cannot reset
that global budget. Shared hand waveforms and collision permissions do not change.

Preserve three separate contexts: the received failed-attempt checkpoint,
retreat execution, and the fresh nominal continuation. Retain their raw events,
scene guards, controller terminals, measured endpoints and monotonic ordering.
The new task uses the refreshed object transform with the same 24 object-frame
candidates, never the failed plan's remaining trajectories. Recovery target
provenance is **supported world telemetry admission**, not a new RGB-D detection
or a real-hardware capability. Initial acquisition remains RGB-D.

## Predeclared Development Matrix

After full regression and a clean source commit, run one normal, one real 8 N
and one real 16 N capture, serially in fresh worlds, under a new directory and
the unchanged 240 s bound. Do not restart an observation timeout or merge any
failure with previous matrices. Normal requires no fabricated recovery;
disturbed captures require the first failed physical probe, verified recovery
and a successful new probe, independent physical placement/upright/home and
clean owned-process exit. Disturbance lifecycle must bind the first probe only.

This first matrix is not repeated reliability acceptance, source-RPC fault
coverage, a matched Python/native comparison or any closed
[v1.1.0 gate](releases/v1.1.0-acceptance.md). Preserve software and runtime failures
at their exact source boundaries before further repairs.

Software regression, 2026-10-05: 2509 Python and 243 C++ cases pass, 2752
distinct cases with no full-suite failures. Fifteen CTest wrappers are not
additional cases. Focused tests pass 98 Python and 50 C++ cases before the final
relay/duplicate-key checks; the full run includes those final checks. These
software results do not prove physical recovery or close a stable gate.

The first completed matrix
retains a normal pass and two failed disturbed continuations. Singleton hand
planning and explicit partial-context verifier composition require repair.

Repair development protocol: preserve the immutable MTC singleton when the
recovery hand is already open. The adapter audits an independent two-point
3 s hold using unchanged finger continuity limits, no arm displacement and
the usual dense collision checks. It still sends and verifies the unchanged
shared measured-start hand waveform; no stage or controller result is omitted.
Scene guard replay is factored from full-task scope so checkpoint/retreat
contexts can be composed explicitly, without changing historical whole-task
verdicts. After full regression and a clean source commit, run exactly one
normal, real 8 N and real 16 N capture under the unchanged 240 s bound in a
new repair directory. Retain the first matrix and all repair failures separately.

Repair software regression: 2511 Python + 249 C++ = 2760 distinct cases pass,
with no full-suite failures/skips. The first compile rejection of immutable
MTC trajectory mutation is retained; the repaired adapter audits a separate
copy and does not mutate the solution. Physical repair results remain pending.

2026-10-06 completion: the source-fixed repair matrix
passes normal and both actual failed-probe recovery captures. All original
failures remain frozen. Source-RPC faults, matched/repeated formal acceptance
and clean reproduction still remain open; no stable release is promoted.
