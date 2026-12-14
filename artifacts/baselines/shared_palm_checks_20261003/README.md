[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# Shared Palm Candidate Development Checks

2026-10-03. All four checks are retained; do not aggregate them into a success
rate or a formal controlled cohort. Candidate policy is opt-in `shared_palm_v1`.

| Check | Runtime source | Outcome | Scope |
| --- | --- | --- | --- |
| Installed graph, first | `729e10d` | FAILED | Correct publications, forced wrapper termination |
| Native MTC plan | `729e10d` | SUCCESS | Ten motions, full geometry/trajectory audit; execution disabled |
| Measured-state RGB-D Gazebo | `729e10d` | SUCCESS | Controller execution plus independent object and home feedback |
| Installed graph, fixed | `ea6ddcf` | SUCCESS | Direct installed node, correct publications, graceful exit |

Physical smoke: lift **0.100668 m**, placement error **0.000217 m**, final tilt
**0.000052 degrees**. The trace contains 524 object pose samples. All 17 started
nodes exited cleanly with acknowledged Gazebo shutdown. The selected shared
candidate in both native checks is `shared_palm_v1_pitch-20_yaw00`.

`archive_manifest.json` contains original artifact hashes and separate outcomes;
`source_bindings.json` verifies **532 source-to-Git bindings**. Capture JSON/logs
have machine roots redacted and log trailing whitespace stripped; numeric
results and the original failure remain.
The archive does not establish frozen pre/post installed-binary provenance.
Recorded commits and matching builds are required for historical reproduction.

From a sourced repository root, verify the curated capture without writing:

```bash
python3 scripts/archive_shared_grasp_checks.py \
  --captures artifacts/baselines/shared_palm_checks_20261003/capture
```

This does not close a paired Python/MTC comparison, formal physical/safety
cohorts, clean reproduction, fixed-candidate ablation, obstacle improvement or
stable v1.1.0 acceptance. Native execution uses the controller adapter, not
`Task.execute`; Gazebo grasping uses physical contact, not an attachment joint.
MTC's 0.035 m finger opening differs from Python's default 0.04 m. Sensor/start
snapshots, IK/planning budgets, contact/recovery and full-task criteria still
need matching. See the [implementation and remaining differences](../../../docs/shared_grasp_candidates.md).
