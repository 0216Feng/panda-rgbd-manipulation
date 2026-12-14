[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Shared Static Collision Scene Checkpoint

Captured on 2026-09-27. Python and native MTC now share **static collision
geometry and the collision robot model**. This is not a controlled task-quality
comparison or an MTC execution result.

| Check | Outcome | Verified scope |
| --- | ---: | --- |
| Exact Python scene readback | 3/3 | Three challenge families; nine boxes and one floor plane each |
| Floor and ownership probes | 3/3 | Four floor tests per scene; attached body and task ACM survive 2.5 s publication |
| Legacy scene regression | 1/1 | Auxiliary box and diff/full-state attached-body semantics |
| Current-source native MTC plans | 3/3 | Ten-motion-stage tasks; 1,926 densely audited states; no execution |
| Default RGB-D physics, 180 s budget | 3/3 | Contact lift, upright placement and complete Python task; **simplified** scene |
| Earlier physical diagnostic, 120 s budget | 0/1 | Return-home timeout; retained separately, not discarded |
| Software and installed graph | pass | 522 colcon-reported tests, no errors/failures/skips; synthetic graph and C++ telemetry |

The physical regression took 109.2, 121.6 and 105.7 s, with mean lift 0.1272 m,
mean placement error 1.3 mm and near-zero final tilt. Three samples give a wide
Wilson 95% success interval of **43.9-100.0%**: not benchmark-scale reliability,
latency improvement or an exact-scene physical gate. MTC's selected direct
transfers are unblocked, so no new detour claim follows.

## Ownership and Model Checks

Opt-in `scene_profile:=gazebo_world` imports the same frozen SDF as MTC, including
table legs, pedestal and auxiliary obstacle. It preserves the SRDF ACM and merges
only the pedestal/base contact pair, once. All scene geometry messages set
`robot_state.is_diff=true`; they must not erase task attachments or overwrite
later task ACMs. Static target inclusion is inspection-only; the task owns a
moving payload. Synthetic target arguments must still match the SDF or use RGB-D.

The probe reads the **live** MoveIt URDF through its parameter service, checks
world/base FK at Z=0.72 m and hashes ten installed collision meshes. Its collision
URDF/joint hash `142f738dc6c34753c1fc965c84b94bcb798f5984c015f1992ad34f1af1c01166`
matches MTC. Planning configuration is explicitly **not compared**. Four sphere
validity requests straddle the loaded floor; a temporary attachment and narrow
task permission survive repeating publication, then are removed/restored.
The probes do not command robot motion. This is an initial axis-aligned SDF
box/plane snapshot, not general SDFormat, live world state or sensor-scene parity.

## Provenance and Retained Failure

The [machine record](cohort_summary.json) names the source fingerprints:

- Readback folders: 123 files, `d0816ec307141995d328e2ea499efbdc9397d26ab65d48c9115285fd6b5ad5d1`.
- MTC folders: 13 runtime files, `c501e7551286b153a0fd5ea76c661945b3408eac29378680a89dea106ced46e7`.
- `physical_180s`: 121 files, `68eec954232dd38795fd76806853aeafa5871fad7491c42654a8f510e1159893`.
- `diagnostic_timeout_120s`: prior-source `ec79ea4a370c17a965291d0eb19a78785e66f5cb84f0a5a1629c2f7d6f72bc9b`.
  Its runner and telemetry test match `v1.1.0-rc.6`; remaining inputs match this
  increment's runtime boundary. It is not pooled with the new source/budget.

The different aggregates cover different file scopes; shared file hashes are
checked individually. MTC folders retain frozen world bytes, including generated
whitespace. Logs are scrubbed only for repository/home paths. The associated
release manifest records the runtime source boundary separately from subsequent
packaging/test-only changes. Prior rc.6 artifacts remain immutable.

The first diagnostic's original report says the gripper action was unavailable.
The retained log instead proves controller activation, grip/release success and
`Executing return_home.` before timeout. That stale `WAITING` reason is not an
infrastructure failure. The corrected runner reports the latest task-owned
planning/execution activity and never substitutes a pipeline verdict for physical
validation. The original report remains unchanged.

## Reproduce and Continue

See [shared_collision_scene.md](../../../docs/shared_collision_scene.md) for the
exact-scene launch and three-family readback protocol. To repeat the separate
default-scene physical regression, use a new output directory:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_gazebo_physics_benchmark.py \
  --trials 3 --rgbd-perception --timeout-s 180 \
  --csv artifacts/runs/shared_scene_regression/physical.csv \
  --markdown artifacts/runs/shared_scene_regression/physical.md \
  --svg artifacts/runs/shared_scene_regression/physical.svg \
  --log-dir artifacts/runs/shared_scene_regression/logs
```

Fair framework comparison still requires matched arm/finger starts, TCP/candidate
families, goals, planning parameters, collision resolution, budgets and stage
thresholds. Add paired repeated/jittered tasks and retained failures afterward.
MTC sensor input, controller/contact execution and independent physical validation
remain open. This prerequisite does not complete M2 or replace frozen v1.0 gates.
