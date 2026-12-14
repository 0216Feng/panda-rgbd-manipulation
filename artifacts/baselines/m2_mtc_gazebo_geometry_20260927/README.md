[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# MTC Static Gazebo Geometry Audit

Scope: **planning only**, 2026-09-27. No Gazebo physics, controller execution,
camera observations, or physical grasp results are produced by this cohort.
The frozen v1.0 physical evidence remains a separate dataset.

## Same-Source Results

All 14 attempts use runtime source fingerprint
`8f9a46a6dcda5e7071ef1be0dd34c3d47510ced3384e6ff7f6c45d1d5d0a1645`.
The [CSV](cohort.csv), [summary](cohort_summary.json), and every attempt's
result, configuration, source manifest, and scrubbed log are retained.

| Case | Attempts | Observed outcome | Native planning time, mean +/- sample SD |
| --- | ---: | --- | ---: |
| Center barrier | 3 | 3 complete audited plans | 1.005 +/- 0.025 s |
| Positive-Y barrier | 3 | 3 complete audited plans | 0.967 +/- 0.086 s |
| Negative-Y barrier | 3 | 3 complete audited plans | 0.791 +/- 0.015 s |
| SDF baseline, existing RGB-D place goal | 1 | complete audited plan | 0.779 s |
| SDF baseline, unsafe legacy default place goal | 1 | correctly rejected by place IK | 7.832 s |
| Legacy simplified manipulation scene | 1 | complete audited plan | 0.493 s |
| Single goal / isolated barrier regressions | 2 | both passed | 0.271 / 0.408 s |

Thus 13 positive cases passed and one negative case failed as expected; this is
not a 14/14 manipulation-success claim. The nine challenge plans audit 5,957
full-robot states. Their sampled straight joint-transfer diagnostics are **not
blocked** for the selected branches. Scene names alone do not prove a detour;
the independent legacy `barrier` regression retains a blocked-direct-path test.
Three repetitions per family are a smoke gate, not a reliability estimate.
Timing excludes launch, model loading, and process cleanup.

The [software gate](software_validation.json) reports 489 pytest and five gtest
cases, plus the CTest report: 495 colcon-reported tests, zero failures/skips.
The [installed graph result](installed_graph_result.json) independently checks
synthetic pose wiring and the C++ trajectory observer, not physical execution.

## What Is Aligned

- The importer reads SDF **collision** shapes, not rendered visuals. Nine boxes
  cover tabletop, four legs, pedestal, payload, main and parked auxiliary
  obstacles; one infinite collision plane represents the floor.
- The robot uses the physical pipeline's expanded Panda Xacro and fixed
  `world -> panda_link0` mounting at 0.72 m. All scene positions are converted
  to Panda-base coordinates. The only permanent mounting exception is the
  pedestal/base-link pair.
- The native node reads loaded shape dimensions/poses back from PlanningScene.
  Four independent sphere/FCL probes straddling the loaded floor validate its
  collision height. The plane has zero local offset and an explicit pose at
  base Z=-0.72 m, avoiding double application of the mounting transform.
- Each world run retains `world.sdf` plus its SHA-256, and `model_inputs.json`
  hashes collision-relevant URDF/joints, ten installed collision meshes, and
  effective SRDF/kinematics/limits/planner settings. Paths use package resources.
  This is a launch-input fingerprint, not an independent native model rehash or
  executable-binary signature.

Supported import scope is an axis-aligned, parent-relative initial snapshot of
box/plane collision models. Rotated or relative-frame poses, nested/includes,
actors, articulated/non-target dynamic models, and environment meshes fail
closed. It is not a general SDFormat loader, live Gazebo-state mirror, or
OctoMap/sensor equivalence claim. The movable target is represented at its
initial SDF pose, then as the planned attached payload.

## Manipulation Gates

World tasks search a bounded family of five tool pitches (0, +/-20, +/-35 deg)
and eight yaw samples with a 0.115 m TCP offset. At most 12 grasp and 16 place IK
solutions per generator are considered under a 40 s native task bound. Existing
legacy profiles keep their earlier policy. No obstacle is moved or collision
gate disabled to obtain these results.

All accepted manipulation plans contain ten motions, including four Cartesian,
three gripper, and four attached-payload stages. The auditor checks bounds and
self/world collisions at <=0.01 rad joint and <=1 mm finger increments,
stage continuity, Cartesian direction/orientation, named finger targets,
attach/detach continuity, narrow/restored touch permissions, >=79 mm planned
lift, <=5 mm placement error, <=0.001 rad final payload tilt, and <=0.001 rad
return-home error. Discrete sampling is not continuous collision certification.

The old default goal `(0.45, -0.16, 0.041)` intersects the parked auxiliary
obstacle and is deliberately retained as a failing case, with the reported
`static_auxiliary_obstacle - target_cube` contact. The baseline RGB-D goal is
explicitly `(0.45, -0.08, 0.041)`; challenge goals are `(0.50, -0.30, 0.041)`.
No automatic goal relocation or partial-plan acceptance is performed.

## Reproduction

After building both packages and sourcing the workspace, use a new output
directory for each attempt. For each of `center_tall_barrier`,
`positive_y_barrier`, and `negative_y_barrier`, repeat this command three times:

```bash
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile manipulation --scene-profile gazebo_world \
  --challenge-scenario center_tall_barrier --timeout-s 90 \
  --output-dir artifacts/runs/mtc_world_center_01
```

Add `--rviz --hold-after-result-s 30` to inspect MTC introspection. This remains
planning visualization, not contact simulation. Baseline positive/negative
controls use the same world with/without the explicit RGB-D goal:

```bash
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile manipulation --scene-profile gazebo_world \
  --place-position 0.45 -0.08 0.041 --timeout-s 90 \
  --output-dir artifacts/runs/mtc_world_rgbd_goal
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile manipulation --scene-profile gazebo_world --timeout-s 90 \
  --output-dir artifacts/runs/mtc_world_invalid_goal
```

The second command must exit 1 with the place-IK collision reason. Legacy
regressions use `--task-profile manipulation --scene-profile baseline`,
`--task-profile single_goal --scene-profile none`, and
`--task-profile multistage --scene-profile barrier`, each with a new output dir.

Before a controlled framework comparison, align the existing Python scene
manager (which still uses its validated simplified default) with this exact
SDF snapshot, then match start states, goals and grasp-policy budgets. Native
MTC sensor inputs and physically validated controller execution remain open.
