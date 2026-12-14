[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](README.zh-CN.md)

# Isolated Sensor Stop Candidate

This optional package builds a Gazebo **8.11.0 only** sensor system with two
declared changes to the Apache-2.0 upstream private implementation: a Stop mutex
and a guard covering the complete Stop/join operation. CMake reverses those two
edits and the modification notice, then checks the exact original source/header SHA-256 and patch positions. Source Git blob IDs,
license and limits are in [UPSTREAM.json](third_party/gz_sim8/UPSTREAM.json).

The native fixture invokes the full upstream Stop body with a substitute worker
that delays exit. Three original concurrent-Stop processes must reproduce the
hang within a five-second parent bound; three serialized counterparts plus empty
and sequential/repeated Stop must exit. A failing reference is intentional
regression evidence, not a newly successful shutdown. This is not a rendered
world, physical task, full SDK root-cause proof or reliability cohort.

Build under a Linux-only PATH to avoid Windows Anaconda CMake dependencies in
WSL. Source ROS first, then run:

```bash
PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  colcon build --packages-select panda_gazebo_sensors --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select panda_gazebo_sensors --event-handlers console_direct+
colcon test-result --test-result-base build/panda_gazebo_sensors
```

The library installs into `lib/panda_gazebo_sensors`, **not** the default plugin
directory. No environment hook or launch default selects it. The system `/opt`
SDK/plugin is never changed. Actual-world selection, loaded-library identity,
original Stop deadline, strict exit and full-task regressions must be verified
before enabling it in a release. Other Gazebo versions fail closed at configure.

## Opt-in Periodic Render Deferral

Only the serialized plugin built with
`-DPANDA_SERIALIZED_SENSOR_BOUNDED_RENDER_DEFERRAL=ON` defers periodic
camera work while a preceding render is still pending. Use a fresh build, or
set the option explicitly to `OFF` and rebuild to return to the default.
It preserves the ECM update and the due time; after 20 simulated milliseconds
it uses the original wait. Pauses, forced or externally triggered updates,
pending sensor creation and battery handling keep the original behavior.

The opt-in build uses the same policy as the timing observer, but does not write
its per-step traces. Keep the exact installed library fingerprint in experiment
records. The policy and Stop fixtures do not replace a fresh end-to-end
qualification of the resulting runtime.
