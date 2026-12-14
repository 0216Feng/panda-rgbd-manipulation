[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Plane Clearance Repair

Local M2 checkpoint, 2026-09-27. Runtime source:
`ab372490425894854f01b469e7fcdc02c7cbb171`. This repairs an observed native
scoring crash and preserves failed gates. It is not stable M2 acceptance,
industrial safety validation or a Python-versus-MTC performance comparison.

## Evidence

| Independent cohort | Result | Boundary |
| --- | --- | --- |
| Original native crash | SIGSEGV reproduced | rc.8 native server; uncommitted diagnostic caller, fingerprint retained |
| Real plane-distance service | 4/4 geometric controls | ±50 mm clear; ±5 mm penetration with 10 mm sphere |
| Exact-SDF full Python planning | 2/3 | Center/negative Y pass; positive Y recovery fails |
| Scoring evidence during these trials | All three have finite responses; no service-crash log | 10/11/11 scored candidates; not an uptime certification |
| Earlier cache-sharing defect | 0/3, all failures retained | Separate `a7a99b6` boundary; not pooled |
| Scored RGB-D Gazebo physical regression | 1/1 | Separate simplified scene; 127.7 mm lift, 2.26 mm placement error |
| Runtime software | 573 checks pass | 558 pytest, 13 gtest cases, two CTest reports; no failures/skips |
| Installed graph | Pass | Synthetic wiring/telemetry only |

Full planning's Wilson 95% interval is **20.8–93.9%**; the single physical
regression has **20.7–100%**. Small regression cohorts do not establish a
reliability improvement. Minimum selected obstacle clearance is only 2.21 mm
in the center scene. Do not infer hardware safety from collision-free plans.

## Repair and Controls

The [original backtrace](crash_reproducer/launch.events.txt) stops in libccd support,
FCL GJK distance and MoveIt `distanceRobot`. Infinite planes are removed only
from a **private distance snapshot**. Analytic two-sided distance uses actual
sphere/box/mesh geometry, link padding/scale and attached bodies. The original
MoveIt collision scene retains the plane. Unsupported geometry, mixed
plane/solid world objects and conditional plane permissions fail closed.
Negative mesh-plane values are projection-based overlap indicators, not exact
penetration depths for arbitrary nonconvex/disconnected meshes. The gate uses
their sign; positive mesh-plane separation is measured from actual triangles.
Installed FCL/libccd/MoveIt package versions are recorded in
[software validation](software_validation.json).

The [actual service probe](plane_controls/result.json) returns
`+40/-5/-5/+40 mm` for a 10 mm sphere at world Z `-50/-5/+5/+50 mm`.
With every box excluded from the ranking channel, it still measures the
original ground (`0.7199675 m` at home). Unknown joints are rejected; subsequent
queries remain responsive. Geometry, ACM and attachments are unchanged after
the temporary probe is removed, including the world copy MoveIt creates on
detach. Existing floor validity and actual finger-collision controls also pass.

Enabled scoring now terminates explicitly on service loss, invalid values or
missing closest pairs. Virtual finger values accompany scoring requests.
The scoring prefix is deeply copied so augmenting diagnostic points cannot
modify the cached execution trajectory. The initial cache defect and four
development probe attempts are retained in separate directories/manifests.

Four promoted/retained manifests bind **504 files** to their respective Git
blobs. The before-crash caller was an uncommitted diagnostic increment: its
complete fingerprint is retained, but is not described as a clean full-commit
performance baseline. Captured text paths are scrubbed; SDF bytes and verdicts
are preserved. Original detailed ROS logs remain locally under
`artifacts/runs/m2_clearance_crash_20260927`.

## Reproduce

Build and source both packages in ROS2 Jazzy. Use fresh output paths.

```bash
colcon build --symlink-install --packages-select panda_manipulation_cpp panda_manipulation
source install/setup.bash
python3 scripts/check_static_scene.py --scene-profile gazebo_world \
  --world artifacts/baselines/m2_virtual_joint_state_20260927/mtc_center/world.sdf \
  --check-clearance --check-virtual-fingers --timeout-s 90 \
  --output-dir artifacts/runs/plane_clearance_probe_new
python3 scripts/run_grasp_candidate_benchmark.py --trials 3 \
  --challenge-obstacles --full-pipeline-plan-only --validate-virtual-gripper \
  --initial-finger-position 0.024 --gripper-open-position 0.035 \
  --scene-profile gazebo_world --timeout-s 180 \
  --output-dir artifacts/runs/plane_clearance_planning_new
python3 scripts/run_gazebo_physics_benchmark.py --trials 1 --rgbd-perception \
  --grasp-candidate-prevalidation --timeout-s 180 \
  --csv artifacts/runs/scored_physical_new.csv \
  --markdown artifacts/runs/scored_physical_new.md \
  --log-dir artifacts/runs/scored_physical_new_logs
```

The first two commands do not execute robot motion; the last runs Gazebo
contact dynamics. Optional `--debug-clearance` prefixes only the score process
with local gdb and requires gdb to be installed.

Next: diagnose positive Y approach branches without weakening contact gates;
match TCP, candidate/contact policy, closing/release targets and planning
budgets before controlled repeated/jittered framework comparisons. Sensor-driven
MTC candidates and physical MTC controller execution remain open.

[Machine summary](cohort_summary.json) · [Planning report](three_scenarios/planning_summary.md) · [Physical report](scored_physical_regression/scored_physical.md) · [ADR](../../../docs/adr/0002-planning-scene-clearance-scoring.md)
