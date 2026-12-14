[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_recovery_admission.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](native_recovery_admission.zh-CN.md)

# Native Recovery Admission Component

This is a prerequisite for native failed-lift recovery, **not an implemented
runtime recovery loop**. The existing MTC task/controller behavior is unchanged.
No new physical-success or matched-comparison claim is made.

The C++ component ports the existing `failed_lift_world_recovery_v1` admission
criteria without changing thresholds: strict successful open result; fresh,
stopped nine-joint feedback; both fingers at the declared open endpoint; fresh
bilateral no-contact receipt; ten distinct post-open poses spanning 0.2–1 s;
maximum 0.1 s gap and 0.15 s age; stable supported upright geometry within the
existing reference envelope; a three-second observation deadline. The receipt
buffer keeps at most 32 measurements and does not invent acquisition timestamps.
Pose normalization occurs only after raw evidence is admitted, preserving raw
measurements for replay. Reuse at scene update requires fresh admission and an
unchanged release/reference identity.

The typed C++ snapshot stores declared release/reference fields. The JSON
diagnostic additionally compares complete raw objects, including extension
fields. Native integration must retain the full release identity across an
acknowledged scene transaction; the typed component alone cannot establish
that transport binding. The receipt buffer needs caller-owned synchronization
when used from concurrent ROS callbacks.

`recovery_admission_audit` is a read-only JSON diagnostic using the installed
RapidJSON parser. It rejects boolean/integer substitutions, malformed or
duplicate fields, and oversized/deep input before admission. Every response
explicitly says no controller command, no scene write and no completed native
runtime recovery. Synthetic evidence can prove component criteria, not force,
contact sensing, native ROS wiring, rollback acknowledgement or physical recovery.

The frozen component checkpoint
retains 2657 distinct passing full regression cases and the initial fixture
failure. It contains no physical sample or completed native recovery loop.

Predeclared validation: Release build, focused C++ criteria/buffer tests,
cross-language raw-fixture rejection and canonicalization checks, then full
Python/C++ regressions. Retain failures. Do not collect or reclassify a physical
recovery sample at this component-only boundary. Next, integrate physical pose
and contact receipts, actual open results, atomic acknowledged scene rollback,
checked retreat/reapproach, reprobe and full task continuation into native MTC;
then predeclare actual normal/8 N/16 N captures at a clean source commit.

Full v1.1.0 acceptance, calibrated start/scene/budget alignment, source-RPC fault
coverage and matched repeated acceptance remain open. After a genuine stable
release, the next bilingual acceptance plan remains mandatory.
