[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](sdk_sensor_selection.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](sdk_sensor_selection.zh-CN.md)

# SDK Sensor Selection Diagnostics

## v1 Outcome

The original v1 matrix
halted at a collector filename defect: 1 FAILED / 7 UNRUN. SDK exit was clean,
but actual library selection and the full hand exercise were not verified.
No candidate qualification follows. A separate corrected v2 is required;
the old row and missing map snapshot must not be regraded or replaced.

## v1 Design

The native candidate
passes substitute-worker Stop checks, but has not yet been qualified in an actual
SDK world. This [frozen eight-case design](protocols/sdk_sensor_selection_v1.json)
compares four stock and four serialized worlds in counterbalanced ABBA/BAAB order.
All cases use the same extended MoveIt graph, retained close/open client, world
bytes, 30 s warm-up floor, 60 s readiness and 20 s dwell. No arm/object task is run.

The diagnostic CLI defaults to `--sensor-implementation stock`. `serialized`
requires an already built optional library. Only the child launch environment
gets a prepended `GZ_SIM_SYSTEM_PLUGIN_PATH`; no global hook, system install or
launch default changes. Before launch, the SDK/plugin bytes are frozen. Actual
owned SDK `/proc/maps` must contain exactly the selected sensor library, with the
same hash, not a stock fallback or two sensor implementations. Both the selected
plugin and loaded ROS libraries must remain unchanged after exit.

The shared executable-input manifest now includes the optional package and
`.cc`/`.hh` files; existing historical manifests and verdicts are unchanged.
The driver also requires the exact previously tested candidate subtree and
binary hash. A rebuilt/different candidate needs a new declared experiment,
not an overwritten row. Stop acknowledgement, original five-second cooperative
exit, failure-only identity-checked attach and bounded owned cleanup remain.

Each failed observation is retained. Missing result/ownership/maps/Stop/cleanup
or changed source/runtime stops the remaining matrix without replacements.
This is an instrumented SDK integration diagnostic, not a causal root-cause
proof, full-task fix, untraced qualification, reliability percentage or formal
physical acceptance. A completely clean matrix cannot prove the historical
intermittent hang is eliminated. All full v1.1 gates remain OPEN.

## v2 Outcome

The v2 matrix
halted at candidate selection: stock_01 SUCCESS, serialized_01 FAILED, six UNRUN.
The SDK still mapped the system library despite the requested child search path;
the gate rejected this fallback. Both SDKs exited cleanly. This does not test or
qualify the candidate library. A separate explicit-SDF binding protocol is next.

## v2 Correction

The separate [v2 design](protocols/sdk_sensor_selection_v2.json) keeps the same
world, graph, two hand goals, warm-up/dwell, eight positions, binary pins and
exit/cleanup deadlines. The collector now recognizes both the plugin alias and
the exact versioned Gazebo 8 library family, then still requires the canonical
selected path and preflight hash. Deleted, duplicate, wrong and changed libraries
still fail; mismatch messages retain the observed sensor paths. A symlink and
versioned actual-map regression fixture cover the v1 defect. v1 is not resumed,
regraded or pooled. The v2 outcome is retained above, without replacement.

## v3 Explicit Binding

Recorded v3 outcome:
all eight attempted, seven passed, one hand goal rejected before controller
activation. All SDKs exited cleanly; actual library maps verify four stock and
three candidate worlds, not the final failed world. No SDK hang or reliability
improvement demonstrated. Next repair pre-dispatch controller readiness; no
replacement/regrade or formal gate. Python 3400 pass; full-task qualification OPEN.

[v3](protocols/sdk_sensor_selection_v3.json) uses `--sensor-binding absolute_sdf`
for both stock and serialized worlds. It replaces only the single world-level
Sensors plugin filename with the selected absolute library path in an output
copy. The immutable base-world hash is retained; derived raw-world hashes are
recorded separately. XML normalized after restoring that filename must match
the base exactly, including every other plugin, geometry, pose, camera, physics
and comment. This is not a claim that the derived world bytes equal the base.

This relies on Gazebo Common's [absolute-library lookup](https://github.com/gazebosim/gz-common/blob/gz-common5_5.8.0/src/SystemPaths.cc),
instead of search-path precedence. Actual owned SDK maps and file hashes are
still decisive. The graph, two hand actions, eight-case order, binary pins and
original timing/cleanup gates do not change. No global hook or base-world edit.
v1/v2 remain separate failed/incomplete cohorts. v3 retains its failure; no full-task,
fresh perception snapshot or stable physical qualification is claimed.

## v4 Startup Admission

The completed v4 evidence
verifies all eight active admissions/library selections/hand exercises. Candidate
SDK exits 4/4 clean; stock exits 3/4 clean, with the failed native sensor-stop
stack retained. Overall capture verdicts stay 7 SUCCESS / 1 FAILED. Python 3431
pass; no full-task, untraced, general reliability or stable-release gate.

The separate [v4 matrix](protocols/sdk_sensor_selection_v4.json) retains v3's
eight positions, binary pins, explicit SDF and original timing gates. It adds
the [initial active-controller readback](hand_startup_admission.md) before the
child's first close, with no action retry, waveform or tolerance change. The
original v3 rejection stays FAILED. This completed diagnostic cannot award full-task,
untraced or stable-release acceptance by itself.
