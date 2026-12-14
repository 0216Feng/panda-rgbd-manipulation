[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Measured Grasp Clearance Checkpoint

Final runtime source: `37a3013cf8deb0ec3c362f844915b52d53b58277`.
This is a bounded repair/regression checkpoint, **not stable M2 acceptance**.

## Scope

`--min-obstacle-clearance-m` is opt-in; the default remains 0 m for backward
compatibility. A positive margin requires candidate prevalidation and finite
measured scoring evidence. Strict selection and recovery selection both enforce
it. The measurement covers the candidate pre-grasp prefix and contact approach,
with configured object exclusions (including the table); it does not prove a
5 mm margin along the whole loaded transfer or industrial safety.

Alternative approach branches are collision checked and remeasured before
selection. Previous rejection flags cannot contaminate a new measured branch;
`clearance_validation_history` and `approach_rejection_reason` retain diagnostics.
Missing scoring evidence still stops the task rather than enabling recovery.

## Separate cohorts

| Cohort | Outcome | Source | Interpretation |
| --- | ---: | --- | --- |
| `positive5mm` | 1/1 full plan | `08125f1` | Exact SDF positive Y, virtual hand |
| `three_scenarios5mm` | 3/3 full plans | `08125f1` | Exact center/positive Y/negative Y |
| `rgbd5mm` | 1/1 physical | `08125f1` | Separate default/simplified scene, RGB-D |
| `rejection1m` | 0/1, expected rejection | `08125f1` | Impossible margin; overwritten reasons exposed |
| `early_prune_three_scenarios` | 2/3 full plans | `87f4941` | Immediate pruning prevented center alternative search; not adopted |
| `remeasured_three_scenarios5mm` | 3/3 full plans | `37a3013` | Final exact-scene regression with branch history |
| `remeasured_rejection1m` | 0/1, expected rejection | `37a3013` | Nine measured candidates rejected; original reasons retained |
| `remeasured_rgbd5mm` | 1/1 physical | `37a3013` | Final separate RGB-D default/simplified-scene regression |

Final three-scene selected approach clearances are **30.75 / 6.14 / 28.58 mm**.
All three finish through release, retreat and virtual home, including four
whole-robot finger-sweep checks per task. No trajectories are physically
executed in these exact-SDF planning cohorts. Wilson 95% for 3/3 is
43.9%-100%, not a reliability guarantee. Raw JSONL/CSV and generated figures are
kept with each cohort; source versions and input profiles are not pooled.

The earlier scored physical run (`rgbd5mm`) independently verifies 127.42 mm
lift, 2.20 mm placement error, upright release and 3.26 mm mean perception
error, in 130.3 s. Its selected approach clearance is 11.05 mm. This is 1/1 in
the **default/simplified** scene, not exact-SDF or MTC physical validation.
Observer totals include candidate/diagnostic trajectories, not only executed
task motion; do not interpret their summed path length as the executed path.

Final-source `remeasured_rgbd5mm` independently passes with **128.66 mm lift,
0.99 mm placement error**, 3.26 mm mean perception error and 131.3 s wall time.
Its selected -90 degree grasp approach clearance is 11.67 mm. This remains
1/1 (Wilson 95% 20.7%-100%), not a fixed/random/obstacle acceptance batch.
The final 1 m negative control records nine measured candidates below the
margin, selects none and stops after scene readiness and virtual hand opening.
All **16 manifests / 2011 file bindings** match their recorded Git sources.

`prior_physical/` retains three separate TCP probes at `141ef71`: synthetic
1/1, RGB-D 1/1, and positive-Y RGB-D 3/3. The explicit clearance margin was not
enabled. These are diagnostic history, not same-source controls of the new gate.
Earlier TCP/pitch failures remain in the [TCP checkpoint](../m2_tcp_branch_diagnostic_20260927/README.md).

## Reproduction and evidence

Build both packages and source the install before running:

```bash
python3 scripts/run_grasp_candidate_benchmark.py \
  --trials 3 --challenge-obstacles --scene-profile gazebo_world \
  --grasp-height-offset 0.115 --grasp-pitch-offset-deg -20 \
  --full-pipeline-plan-only --validate-virtual-gripper \
  --initial-finger-position 0.024 --gripper-open-position 0.035 \
  --min-obstacle-clearance-m 0.005 --timeout-s 240 \
  --output-dir artifacts/runs/my_clearance_regression
python3 artifacts/baselines/m2_clearance_gate_20261001/verify_source_bindings.py
```

Software checks at the final runtime: **613** colcon reports (598 pytest cases,
13 gtest cases and two CTest reports), no errors/failures/skips. Test XML is
retained. The separate `08125f1` installed synthetic graph result passes wiring
and C++ telemetry, but its SIGINT teardown exposes KeyboardInterrupt exits and
`scene_manager` duplicate shutdown; clean shutdown is **not** verified.
The sanitized original launch log is retained rather than silently discarded.

Only repository/home prefixes in curated logs and JSONL are scrubbed to
`<repo>` / `<home>`. Original ignored runs remain local. Git-blob bindings,
not the current working tree, establish each recorded source boundary.

Remaining: controlled repeated/jittered comparison with matched Python/MTC task
policies, sensor-driven MTC inputs, real controller execution of MTC, custom
planning contribution, clean shutdown and the frozen stable-release cohorts.
