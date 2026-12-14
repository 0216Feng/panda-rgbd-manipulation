[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# Execution Candidate Attachment Repair

One predeclared fresh-world RGB-D development smoke on `e82ed8e`, 2026-10-03.
**SUCCESS**, 125.388 s. Independent Gazebo verification measured 119.311 mm
lift, 5.060 mm placement error and 0.0000129 degrees final tilt. The pipeline
completed tactile release, retreat and return-home execution. No independent
measured-home collector or strict-shutdown proof is present here.

Streaming proposals no longer replace execution-owned geometry; calibration
republishes its local payload transform. Collision checks and the ACM are
unchanged. Descent stage 6 fraction is 1.000. Actual dual-finger commands have
35/24/35 mm nominal goals, no retries, and selection remains
`shared_palm_v1_pitch-20_yaw00`. No rejection probe was triggered. This is not
an attachment readback at every successful stage or proof of general reliability.

Keep the [previous failed diagnosis](../execution_descent_diagnostic_20261003/README.md)
separate. Do not pool outcomes, rank frameworks or compare their total elapsed
time. Starts, snapshots, budgets, dynamics, recovery and criteria remain partly
unmatched. RGB-D uses an upright prior; Gazebo truth participates in payload
calibration and independent validation. No real robot was tested.

179 Git bindings and the normalized capture were reverified on Linux:

```bash
python3 scripts/archive_shared_hand_checks.py --python-capture \
  artifacts/baselines/candidate_attachment_repair_20261003/capture/shared_hand_python_descent_authority_fix_20261003
```

Software checks: 1,453 Python cases, 91 Google Test cases, nine CTest wrappers;
1,553 checks but 1,544 distinct cases. See [scope](software_validation.json)
and the [open release gates](../../../docs/releases/v1.1.0-acceptance.md).
