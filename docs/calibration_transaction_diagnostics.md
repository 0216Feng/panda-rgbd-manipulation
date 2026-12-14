[English](calibration_transaction_diagnostics.md) | [简体中文](calibration_transaction_diagnostics.zh-CN.md)

# Calibration Transaction Rejection Diagnostics

The first normal reset-v4 qualification
failed after settling and suffix planning, before applying the calibrated scene.
Its source did not save the exact rejected pose. Later physical trace samples
cannot recover that missing observation or prove the cause.

The native full-pose transaction now retains finite geometric rejections as
`native_calibration_stability_rejected`, with `verified: false` and the original
exception reason. The original exception is rethrown; no scene application or
subsequent command is authorized by this diagnostic. Successful checkpoints keep
their existing event name and `verified: true`.

Both forms carry `native_calibration_stability_observation_v1`, the checkpoint,
complete reference/current world pose samples and receipt timestamps, both joint
feedback snapshots, observation time, and computed translation/rotation deltas.
The 2 mm / 1 degree transaction bounds and preceding freshness, frame, order and
held-joint checks are unchanged. Invalid data rejected before geometric evaluation
does not gain a fabricated numeric delta or a success event.

The capture reader independently recomputes diagnostic deltas and binds the
reference to the recorded calibration measurement. Any rejected transaction event
prevents a successful calibration readback, even alongside success checkpoints.
Historical successful records without the new optional diagnostic fields remain
readable; this does not promote historical captures into new qualification.

This is observability work, not a physical stability repair. A new clean-source
physical run is required to establish whether the guard recurs and capture its
exact observation. Preserve all original outcomes and unrun slots. Do not relax
thresholds, refresh calibration silently, restart failed qualification slots, or
claim a simulator measurement is a visual 6D pose or real-hardware precision.
