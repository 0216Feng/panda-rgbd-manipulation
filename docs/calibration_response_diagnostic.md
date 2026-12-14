[English](calibration_response_diagnostic.md) | [简体中文](calibration_response_diagnostic.zh-CN.md)

# Calibration Response Diagnostics

`scripts/analyze_calibration_response.py` reads a retained Native capture. It does
not launch Gazebo, publish commands, modify measurements, or change a verdict.
Output is a new immutable JSON file outside the input capture directory.

```bash
python3 scripts/analyze_calibration_response.py \
  --capture artifacts/runs/YOUR_SESSION/tasks/YOUR_CASE/attempt_001 \
  --output artifacts/runs/YOUR_REVIEW/response.json
```

For stability checks it reports the shortest rotation vector in the common
parent frame: `q_sample * inverse(q_reference)`. This is not an Euler-angle
difference or an object-local axis. Quaternion signs do not affect the result;
the identity has no defined axis. Malformed poses and frame mismatches fail.

For the existing completed, zero-refresh controlled-stress captures, it replays
the declared command lifecycle, binds the exact calibration reference, and
segments retained pose receipts into before-apply, while-commanded, and
after-clear intervals. It reports samples, rotation/translation peaks, signed
projection onto the commanded torque axis, and observation gaps. Missing phases
remain unknown (`null`), not zero. Post-clear rotation is not a pulse-only peak.
Input hashes are retained. Refreshing transactions are deliberately unsupported
by this initial response reader, not silently merged with the original reference.

The Pose bridge has no acquisition header. Receipt alignment and a retained
50 ms sample interval cannot prove continuous motion during a 50 ms pulse.
Published torque is not measured transferred torque; configured friction/PID
values are not contact-force measurements. The output never awards physical
refresh, causality, qualification, hardware safety, or stable acceptance. Existing
natural/stress matrices and their original outcomes remain unchanged.

For separately declared new captures, the [passive contact observer](calibration_contact_observer.md)
retains raw contact/body-wrench, pose and joint receipts without changing the old trace policy.
