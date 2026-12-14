[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](prediction_source_snapshot.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](prediction_source_snapshot.zh-CN.md)

# Authoritative Prediction Source Snapshot

## Diagnosed Failure

The frozen 16 N follow-up
fails before injection. Its acknowledged MoveIt contact events contain one world
target, but all 72 private endpoint calls see neither a world nor an attached
target. Their retained reasons reject source ownership, not collision-aware IK.
The old server clones an asynchronous `/monitored_planning_scene` mirror; its
missing target is not repaired by changing IK seeds. Earlier evidence is frozen.

## Source Contract

`authoritative_scene_snapshot_v1` replaces mirror-dependent evaluation with a
read-only `/get_planning_scene` request on every private prediction. Request all
ten component bits (1023): settings, complete robot state/attachments, world
names/geometry, octomap, transforms, ACM, padding/scaling and colors. Service
availability and response share a two-second steady-clock budget. A separate
client callback group allows the executor to deliver the response while the
serial prediction callback waits. Remove timed-out pending requests. No cached
fallback, controller command or global scene update is introduced.

Require a full, matching-model scene, all nine finite in-bounds Panda joints,
and the existing source payload/contact phase before constructing a request-local
scene. Preserve full geometry and unrelated collision policy. The six-second
prediction deadline remains unchanged; planning uses at most the requested
five-second cap and remaining time, reserving 50 ms for response validation.
Retain the actual planning budget and distinct source/request/budget versus
IK/Cartesian/planning/path failure stages. No collision threshold is relaxed.

The Python client binds each source scope to its acknowledged phase sequence
and expected snapshot. Missing/different source, source timeout, malformed
metadata or RPC failure stops the task; it is not a geometric seed rejection.
Real IK/path failures can still use the existing bounded search. New captures
retain and replay source acquisition metadata, request ownership and wall budgets
using hash-bound Git code. Old archives use their old source and grades.

## Predeclared Development Follow-up

Build and test both packages, commit a clean source, then repeat exactly one
normal control, one 8 N and one 16 N capture using the
[fixed fault protocol](protocols/shared_recovery_fault_coverage_v1.md). Use a new
output directory. Keep world, model, friction, controllers, candidates, physical
gates and fault pulses unchanged. Keep all failures; do not merge source-separated
matrices or infer recovery reliability. Inspect synchronized source coverage
separately from injection, failed lift and recovery effectiveness.

This RPC is an observation, not a lock spanning planning/execution, a scene
version protocol, sensor acquisition timestamp or continuous collision proof.
Controlled repeat cohorts, native recovery, calibration/budget/start/scene
alignment and stable v1.1.0/M2 acceptance remain OPEN. A later declared timeout
fault and full-scene identity audit remain useful independent checks.
