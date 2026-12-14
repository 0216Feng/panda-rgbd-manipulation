[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](reset_profile_v4.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](reset_profile_v4.zh-CN.md)

# Normal Reset-v4 Candidate

`full_pose_settled_reset_v4` selects the existing full-pose calibration plus
`shared_payload_settling_reset_v2`, with no disturbance fixture. It is an execution
configuration, not a product release or a change to factory/CLI defaults. Legacy,
full-pose v2 and settled v3 manifests remain unchanged. Source targets still come
from new RGB-D snapshots; held-payload calibration/validation explicitly use
simulator pose truth, not claimed visual 6D or hardware validation.

The profile is wired to the random-scene runner and shared per-capture reader.
Other fixed/obstacle/stop dispatch adaptation and all final release gates remain
separate work. No trial count, scene order, physical limit or planning budget is
reduced. Ordinary v4 requires an explicit disturbance-free capture record;
instrumented routes, pulses, experimental margins and failed original results
remain rejected.

From a clean committed workspace with the ROS overlay loaded, plan only:

```bash
python3 scripts/run_random_regression.py --mode qualification \
  --execution-profile full_pose_settled_reset_v4 \
  --output-dir artifacts/runs/reset_v4_qualification_plan
```

This creates three source and six task positions UNRUN, with zero ROS dispatch.
That directory cannot be resumed. Actual qualification needs a new directory:

```bash
python3 scripts/run_random_regression.py --mode qualification --execute \
  --execution-profile full_pose_settled_reset_v4 \
  --output-dir artifacts/runs/reset_v4_qualification_new
```

All three action-free visual sources must pass and freeze before any task. The
negative-Y/center-Y/positive-Y source pairings run both backends in fresh worlds.
All six complete tasks must pass original and independent physical, home, scene,
budget, controller and strict-cleanup checks. Failures and UNRUN remain; no resume,
replacement or reduced denominator. A pass is **DEVELOPMENT_PASS**, not the formal
random gate or release acceptance.

A later cohort must use the same clean commit/runtime and independently replays
that qualification; a green summary alone is insufficient. It acquires 30 new
sources before 60 tasks, requiring 27/30 per backend and 9/10 in every stratum,
with no unexplained controller or integrity/cleanup failure. Do not change source
or commit evidence between qualification and a same-source cohort. Versioned
plans/input bindings prevent borrowing v3 or single-diagnostic readiness.
