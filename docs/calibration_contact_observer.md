[English](calibration_contact_observer.md) | [简体中文](calibration_contact_observer.zh-CN.md)

# Passive Calibration Contact Observation

This opt-in simulation diagnostic reuses the Native evidence collector. It adds
subscriptions, not a controller, wrench publisher, scene writer, or pose writer.
Normal launches and qualification readers do not enable or admit it implicitly.
Extra observation/serialization load can affect scheduling, so these captures
are not unmodified-operation reliability or cross-framework timing evidence.

The first fresh, unapplied calibration checkpoint opens one fixed two-second
receipt window. The recorder retains the latest pre-trigger pose/joint/contact
packet, then raw callbacks without retention thinning. It does not change the
world's 30 Hz PosePublisher, create acquisition stamps, or extend the window on
transaction two. Each stream is capped at 1024 packets; total encoded packet
storage is capped at 32 MiB with bounded message depth/leaves. Capacity/format
faults fail readback rather than silently truncate a successful capture.

Original ROS headers, collision/body names, positions, normals, depths and both
body wrenches remain in their message structure. Nonfinite readings (for example
unavailable joint effort) use explicit `nonfinite_float` tags, never zero.
Empty wrench arrays and empty/unknown frame IDs stay explicit. Do not sum or
project contact moments into world coordinates without confirming frame and
moment-reference semantics. Receipt proximity does not make messages physically
simultaneous, and this best-effort subscriber cannot prove delivery of every
sensor message or continuous response between receipts.

The standalone capability probe freezes **one fresh RGB-D source and one Native
task**, using the existing 0.015 N*m world-Y, 50 ms pulse. It does not increase
torque or grip force. Source purpose, source commit/runtime, actual SDK/sensor,
controlled snapshot, scene, normal physics/home/cleanup checks and observer
packet replay remain explicit. It is not a new reliability denominator or an
extension of the completed natural/stress matrices.

```bash
python3 scripts/run_calibration_contact_probe.py \
  --output-dir artifacts/runs/contact_probe
python3 scripts/run_calibration_contact_probe.py \
  --output-dir artifacts/runs/contact_probe --resume --execute
```

Use clean committed source and the registered runtime. Pause signals finish the
current capture and stop at the source/task boundary. Resume replays durable
verdicts; recorded failures are never retried. A partial directory without a
durable supervision result requires an audit, not an automatic replacement.
The probe reports raw wrench availability, not contact-frame verification,
transferred world torque, refresh recovery, qualification, or stable acceptance.
See also [response analysis](calibration_response_diagnostic.md).
