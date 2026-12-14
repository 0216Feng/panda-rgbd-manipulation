[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](planned_open_preclose.md) [![Simplified Chinese](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](planned_open_preclose.zh-CN.md)

# Planned-open Preclose Admission

The frozen physical checkpoint
passes the declared normal, 8 N and 16 N probes; both faults actually cause a
failed lift and one completed recovery. This is coverage, not repeated reliability.

Development correction after the frozen actual-model diagnosis.
`planned_open_preclose_v1` is mandatory when Python uses both shared hand goals
and shared payload contacts. Legacy/default workflows remain unchanged. At that
frozen Python checkpoint, native MTC had not implemented this contract. A later
[native initial-approach guard](native_planned_open.md) is verified separately;
native recovery and full controlled alignment remain OPEN.

For every OMPL-connected candidate, construct an explicit nine-joint private
state: retain the seven arm endpoint positions and set both fingers to the
existing 35 mm open goal. The verified world target is copied, not regenerated
from the future placement pose. Use the existing bounded private Cartesian
prediction service in `READY_WORLD`, where finger/target contact is forbidden,
to check exact pre-grasp alignment and the forward grasp approach. This changes
no global ACM, candidate inventory, model, hand command or recovery policy.

Require **fraction 1.0**, complete finite nine-joint endpoint, unchanged 35 mm
fingers and a matching arm trajectory endpoint. A 0.98/0.99 path stopping before
an interfering grasp endpoint cannot pass this additional admission gate.
Existing downstream Cartesian, joint-margin, clearance, controller, 2 mm drift,
physical-lift, placement, home and clean-exit gates remain unchanged. Scoring
also carries the planned fingers rather than inheriting live ones. Both direct
and bounded-fallback selection require the successful admission record.

The report retains private request sequence, nine-joint request, complete
endpoint, arm trajectory endpoint, fraction and rejection. Frozen replay binds
these to source-owned private scene observations; failures are not promoted or
removed. Readback is not a transactional scene lock or continuous physical
collision guarantee. Geometry admission does not prove grip force or task success.

Predeclared validation: complete software regressions, then the unchanged
three-case shared recovery protocol (normal, 8 N, 16 N; one attempt each) at a
new clean source boundary, preserving all outcomes. No extra retries or weakening
of thresholds is authorized by this correction. These are development coverage
probes, not paired/native comparison, formal reliability or stable v1.1.0/M2.

## Refreshed Recovery Admission

The source-bound physical checkpoint
passes one normal and two actual fault-recovery probes with 2,464 passing software
cases. This is Python coverage, not native parity or formal repeated acceptance.

`planned_open_recovery_v1` extends the same private, unmasked **fraction 1.0**
contract to each shared failed-lift reapproach. After acknowledged world-owner
rollback and completed retreat, require the current refreshed candidate, the
same rollback scene sequence and measured arm joints. Predict the one-waypoint
grasp approach with both fingers at the unchanged 35 mm goal. Execute that
checked trajectory, not a second path planned under the global contact mask.
Timing, start-state and execution replans re-enter this gate; rejection stops
the task without executing a partial approach or closing the fingers.

Retain every check and bind the ultimately executed check to the rollback,
refreshed target/waypoint, private RPC source, recovery attempt and controller
motion step. Prior checks do not admit a refreshed pose. The same controller,
physical measurement, home and shutdown rules apply; native MTC remains OPEN.

Before any new physical capture: run focused and complete software regressions,
then commit a clean source boundary. Run exactly one unchanged normal, 8 N and
16 N probe each using the existing three-case fault study, preserving failures.
This scope adds recovery-geometry admission, not a reliability cohort, broader
recovery envelope, calibration parity or source-RPC fault coverage.
