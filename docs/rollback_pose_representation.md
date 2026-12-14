[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](rollback_pose_representation.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](rollback_pose_representation.zh-CN.md)

# Measured Rollback Pose Representation

## Diagnosis and Correction

The frozen 8 N diagnostic
remains FAILED despite its successful physical outcome. Raw admission samples
retain quaternion components as received. Collision-object construction uses
`PoseSpec.as_dict()`, which normalizes those components. The old exact audit
compares the resulting message to raw components; a maximum component difference
of `1.1102230246251565e-16` triggers the failure while positions are identical.

`admitted_scene_pose` validates the original complete admission, then serializes
its final world pose once using the existing quaternion representation. Both
message construction and independent replay use that deterministic mapping.
The expected message must still match exactly: no pose tolerance, antipodal
equivalence, scaling tolerance or extra primitive transform is added to this
equality gate. Original raw measurements remain unmodified in the evidence.

Focused tests also expose nonunit arithmetic in admission rotation distance:
dot products of accepted near-unit but unnormalized quaternions can falsely
reject stationary samples. Rotation distance and tilt now use unit rotations
after the same finite/type/unit-norm validation. The existing 1 degree settled
rotation and 5 degree reference/tilt gates remain unchanged, with tests on both
sides of the 5 degree boundary. Position, sample, contact, controller, freshness,
physical lift, collision, home and cleanup requirements are not relaxed.

Tests cover positive/negative near-unit representations, raw-measurement
immutability, live ROS message equality, exact single-ULP position/orientation
corruption, raw/antipodal/scaled substitutions, foreign frames and primitive
transforms, alongside failed/stale/unsafe admission. Frozen old verifiers retain
their original source and failure labels, rather than using this correction to
regrade earlier captures.

## Predeclared Follow-up

Build both packages and run all Python and C++ tests. Commit clean source before
collecting exactly one normal, one fixed 8 N and one fixed 16 N capture under the
[unchanged fault protocol](protocols/shared_recovery_fault_coverage_v1.md).
Use a new output directory with the existing study runner. Keep world/model,
friction, candidates, controllers, planning/source budgets and fault timing fixed.
All three terminal records, raw evidence, failures and source/build identities
must be retained. Replay original and normalized evidence with hash-bound source.

Grade source acquisition, actual injection, measured failed lift, completed
recovery, full physical/home outcome and clean shutdown separately. These are
three source-bound diagnostics, not repeated reliability acceptance or a
Python/MTC ranking. No new tag, release or upload follows automatically.

Actual source RPC timeout/availability faults, repeat cohorts, full-scene identity,
native recovery and calibration/frame/budget/start/snapshot alignment remain
independent next gates. Stable v1.1.0/M2 is still OPEN.
