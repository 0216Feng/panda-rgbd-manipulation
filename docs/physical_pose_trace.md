[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](physical_pose_trace.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](physical_pose_trace.zh-CN.md)

# Physical Pose Diagnostics

`--observe-physical-trace` is an opt-in switch on the Python/native development
smoke runners. The existing Gazebo validator records the configured headerless
target `Pose` bridge to `validator_physical_pose_trace.json`. It does not publish
poses, call controllers, alter planning scenes or supply perception/control input.
The source is simulation ground truth, not RGB-D 6D orientation.

Each retained sample preserves position/quaternion floats and node-clock, steady
and system **receipt** timestamps. The node's existing `use_sim_time` setting is
recorded, not changed: Python/native validator settle timers retain their previous
clock behavior. The bridge's world-coordinate assumption is explicit; the message
has no header, frame or acquisition timestamp. Do not reinterpret receipt stamps
as acquisition times. Sampling is at most 20 Hz and 12000 samples; invalid samples
and capacity drops are explicit and cause the requested trace audit to fail.
Trace output is new-file-only and is finalized at validation or shutdown.

```bash
python3 scripts/analyze_physical_pose_trace.py \
  --trace artifacts/runs/NEW/python/validator_physical_pose_trace.json \
  --log artifacts/runs/NEW/python/trial_001.log \
  --output artifacts/runs/NEW/python/tilt_diagnostic.json
```

The analyzer reports the first observed tilt above 15 degrees and the preceding
related task log, when available. This is receipt/log-time correlation, not exact
impact time, collision causality or a new task verdict. Missing stage logs remain
missing. It never changes historical result files. Nonfinite or overflowed
quaternions now fail the existing uprightness check rather than appear upright.

## Predeclared Integration

After a clean source commit and full regression, run one Python and one native
control in fresh worlds at `artifacts/runs/shared_model_trace_20261009/captures/`.
Use shared admission/geometry/hand/contact policies, measured recovery and
`--observe-physical-trace`, with no injected disturbance. Reuse historical snapshot
`afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519`;
do not reacquire it. Preserve previous failures. Each attempt executes once,
Python/native bounds stay 300/240 s; missing terminal evidence stops the matrix.

In guarded native mode only, the SRDF now uses the same configuration-generation
path as active MoveIt. Exact-byte model checks remain unchanged; legacy generation
is preserved when admission is disabled. No motion algorithm, controller waveform
or physical acceptance threshold is changed for this diagnostic capture.
Require physical/upright/home/clean-exit results, replayed admission, complete trace
and exact static signature equality before declaring this prerequisite passed.
Task/physical/capture outcomes remain separate even when task actions succeed.

Software prerequisite: 2686 Python + 272 C++ = 2958 distinct passing cases;
225 focused cases and 15 CTest wrappers are not extra. Preserve the first full-suite
2678-pass/5-fail evidence (optional shutdown and brittle parameter-text assertions).
Calibration, arm timing/search/recovery budgets, repeated formal cohorts and all
[v1.1.0 gates](releases/v1.1.0-acceptance.md) remain OPEN.

The complete controls
now both pass, including initial model/state/static-scene equality within the
declared measured-state envelopes. Both traces show transient tilt above 21 degrees
despite final upright placement. Keep the previous toppling failure; investigate
relative object/hand motion before claiming reliable grasp stability.
