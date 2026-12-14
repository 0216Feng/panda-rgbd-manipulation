[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](virtual_joint_state.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](virtual_joint_state.zh-CN.md)

# Virtual Joint State Contract

Planning-only tasks must carry the complete commanded robot state between
stages. An arm-only endpoint must not erase the fingers; return-home must
start at the preceding virtual endpoint, not unmoved Gazebo feedback.

## Implemented Contract

- Explicit home contains seven arm joints and both finger variables. Sparse
  trajectory endpoints merge into the prior named state, preserving all
  uncommanded joints. Duplicate names/nonfinite values are rejected.
- `validate_plan_only_gripper` is opt-in and defaults to false. It opens the
  hand **before** candidate prevalidation; opening and later arm planning
  therefore use the same hand state. Physical-controller behavior is unchanged.
- Dense synchronized finger samples retain arm positions, include both
  endpoints, and advance by at most 1 mm. Whole-robot `GetStateValidity` checks
  use an empty group and robot-state diffs to preserve scene-owned payloads.
- A five-second **total wall-time** deadline bounds each hand stage. Collision,
  missing data or timeout fails closed; only a fully validated sweep commits
  its endpoint. Late callbacks cannot advance a completed/failed stage.
- Virtual home starts from the actual virtual retreat endpoint and constrains
  only seven arm joints. Actual execution still uses measured state.
- MTC reports its actual nine-variable initial state, rather than merely a
  declared configuration. Its runner rejects missing or mismatched readback.

## Reproduce

Use a ROS2 Jazzy workspace with both project packages built and sourced.
Choose new output directories; do not overwrite frozen evidence.

```bash
python3 scripts/run_grasp_candidate_benchmark.py --trials 3 \
  --challenge-obstacles --full-pipeline-plan-only --validate-virtual-gripper \
  --initial-finger-position 0.024 --gripper-open-position 0.035 \
  --scene-profile gazebo_world --timeout-s 180 \
  --output-dir artifacts/runs/virtual_joint_state_new

python3 scripts/run_mtc_plan_smoke.py --task-profile manipulation \
  --scene-profile gazebo_world --challenge-scenario center_tall_barrier \
  --place-position 0.50 0.30 0.041 \
  --output-dir artifacts/runs/mtc_virtual_center_new

python3 scripts/check_static_scene.py --scene-profile gazebo_world \
  --world artifacts/runs/mtc_virtual_center_new/world.sdf \
  --reference-model-inputs artifacts/runs/mtc_virtual_center_new/model_inputs.json \
  --check-virtual-fingers --output-dir artifacts/runs/finger_negative_new
```

Repeat the MTC command with `positive_y_barrier` and `negative_y_barrier` and
unique directories. No controller execution occurs in these planning/probe
commands. The negative control adds a sphere to one request only and requires
an actual finger/sphere contact; it does not mutate the global scene.

## Evidence and Next Gate

[Source-bound checkpoint](../artifacts/baselines/m2_virtual_joint_state_20260927/README.md):
Python exact-scene full chain 2/3, MTC planning 3/3, one live collision negative
control, and one **separate default-scene physical** regression. The positive Y
timeout is still a failure, not evidence of successful recovery.
All three Python logs also record clearance scoring server exit `-11`.
Recorded pipeline success is not healthy-service acceptance (0/3); fix and
fail-closed reporting are required before a stable release.

This matches explicit initial joints and opening only. Python closes to
0.022 m/releases to 0.028 m; MTC closes to 0.024 m. Match TCP/candidate families,
target-object lifecycle/touch policy, planner configuration/resolution,
budgets and acceptance before measuring framework differences. Continue with
positive Y failure diagnosis, a controlled repeated/jittered matrix,
sensor-driven MTC candidates and controller/contact execution. M2 remains open.
