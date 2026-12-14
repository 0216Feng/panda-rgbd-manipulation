[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 MTC Multi-Stage Planning Smoke

This immutable artifact extends the native C++ MoveIt Task Constructor smoke
from one motion stage to a serial task with three state-propagating stages:

1. `move to pre-grasp`
2. `transfer above place`
3. `return home`

The complete task produced one solution in `0.299680 s` through OMPL and the
named `RRTConnectkConfigDefault` configuration.

- Final state: `SUCCESS`
- Motion stages: 3/3
- Solutions: 1
- Start state: fixed Panda home joint positions
- Controller execution: no
- Physical execution verified: no
- Source fingerprint: `adfabb7d642e99cfd300b0d1f0c175a1a2b3301d8b9c87fc787105e55f814f33`

This proves serial MTC state propagation and return-home planning, but it is
still a joint-space planning smoke. The task does not yet include PlanningScene
objects, Cartesian approach/lift stages, gripper semantics, contact, or physical
execution.

Reproduce it after building and sourcing the workspace:

```bash
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile multistage \
  --output-dir artifacts/runs/mtc_multistage
```

Add `--rviz --hold-after-result-s 30` to inspect the MTC solution. The
machine-readable verdict, runtime versions, source manifest, and sanitized log
are retained beside this document.
