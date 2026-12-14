[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](declared_scene_adapter.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](declared_scene_adapter.zh-CN.md)

# Declared Changed-World Capture Adapter

Fresh source-3abcb31 development qualification
completes all three Y-stratum acquisitions and six physical tasks, separately
from six action-free observations. Original failure/UNRUN records remain;
no errno 61 repair or formal random gate is claimed. Frozen v1/v2 manifests and
their readiness flags are unchanged; the larger source-bound corpus/runner is next.

First source-bound development
passes both negative-Y tasks but halts on a center-Y acquisition error; five
positions stay UNRUN. Three instrumented no-action diagnostics do not reproduce
the error and cannot replace qualification. Full Python 3563 pass; broader
adapter qualification remains incomplete.

`declared_regression_scene_v1` derives thirty random or thirty obstacle scene
units from the unchanged [frozen order](regression_cohorts_v2.json). A unit ID
omits the backend suffix, for example `random.negative_y.01`. Both members of
each pair share exactly the declared setup. No arbitrary target/world override,
new seed, altered sample count or easier replacement is accepted by this adapter.

The source acquisition and both task collectors accept `--regression-scene`.
Omitting it preserves the original base-world bytes. Selecting a unit requires
the pinned base world and explicit `--sensor-implementation serialized
--sensor-binding absolute_sdf`. Only the target XY and, for obstacle units, the
declared obstacle pose/box sizes change. Cameras, robot mounting, inertial and
contact properties, all other XML and comments remain unchanged. The common
sensor binder then changes only the Sensors plugin filename. Metadata retains
the original base, scene-world and final derived-world identities separately.

Setup coordinates create the world; they are not a planner target shortcut.
Every changed world must first acquire its own action-free RGB-D snapshot.
Task collectors require that snapshot on the same source commit, with identical
derived-world bytes and existing shared geometry/start-scene admission. Native
and Python launch the same generated world and build their planning scene from
it. Targets continue to use the exact frozen visual center and unchanged live
guard, with the disclosed upright prior, not truth or visually estimated 6D pose.

```bash
python3 scripts/capture_controlled_rgbd_snapshot.py \
  --output-dir artifacts/runs/my_changed_source \
  --regression-scene random.negative_y.01 \
  --sensor-implementation serialized --sensor-binding absolute_sdf
```

Use `regression_scene.command()` for full-profile task commands rather than
omitting individual execution guards. The existing 40 s computation, 240 s
outer bound, hand/contact/timing/recovery/numeric policies, physical thresholds,
measured home, finite command-distance and strict Stop/cleanup remain intact.

`declared_scene_development_capture_v1` is an explicit independent-reader context,
not a formal cohort gate. It reconstructs the declared world from the pinned
base and actual frozen sensor identity, verifies the visual source and exact
task adoption, and retains all original physical/controller/readback checks.
Mixed fixed/changed contexts, another scene, altered metadata/bytes/runtime,
an old source or a missing live-input proof fail closed. Default v1 and explicit
v2 fixed readers still reject changed inputs.

Implementation and offline tests alone do not qualify the random/obstacle
adapters. Run same-source, action-free acquisition plus both complete physical
tasks across the declared strata first, preserving every failed qualification.
Only after qualification may a separate preregistered cohort run all original
positions without replacement; development captures do not enter its denominator.
The [fixed cohort](../artifacts/baselines/sensor_fixed_v2_20261018/README.md) remains
bound to its own earlier source. Wider and final-release gates remain OPEN.
