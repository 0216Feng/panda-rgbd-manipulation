[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](full_sensor_execution.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](full_sensor_execution.zh-CN.md)

# Explicit Sensor Runtime in Full Tasks

Recorded same-source pair:
native and Python both complete task, physics, home, finite command distances,
runtime identity and strict untraced exit. Python 3484 pass. One per backend is
not repeated reliability or the old frozen schedule; new input/world requires
an explicitly versioned subsequent protocol, with old limits retained.

Both development collectors now accept `--sensor-implementation stock|serialized`
and optional `--sensor-binding search_path|absolute_sdf`. With no implementation
flag, legacy world bytes and behavior remain. Explicit serialized mode defaults
to absolute SDF binding using the shared module validated by the
new source capture.
The controlled snapshot must match the actual derived world, not the old base.

Explicit runtime observation requires strict, headless native services and no
debugger/attach options. Both collectors freeze SDK/plugin files, then use one
read-only owned SDK map observation in their existing loops. Startup without a
logged SDK or mapped sensor is pending; a wrong, traced, stopped or changed
identity is fatal, not repeatedly polled until it happens to look correct.
The observed report and post-run file checks are saved separately from the
existing five-role owned execution identity. This is not a pre-motion safety
interlock or continuous debugger monitor. It adds no control node/ROS client,
planner retry or task-budget extension.

Config records `selected_sensor_runtime_before`, world binding and base/derived
hashes. Result records `selected_sensor_runtime`; failure cannot be hidden by a
successful physics result. Native strict health now requires original cooperative
SDK exit and empty owned group for normal tasks too, not merely Stop acknowledgement.
Historical verdicts remain unchanged. Physical outcomes remain separate from
capture/runtime failures.

[The declared two-backend development check](protocols/full_sensor_normal_pair_v1.json)
uses one newly acquired frozen RGB-D input, explicit project plugin and the
existing fixed-runner COMMON/NATIVE/PYTHON argument profiles, including 40 s
cumulative computation and 240 s outer bounds. It does not dispatch the frozen
20-case schedule or change its old snapshot/world identities. The new input and
derived world cannot silently qualify that old protocol. One complete run per
backend, even if successful, is not repeated reliability or framework ranking.
The measured traces, command distances, home observation, payload/contact/
numeric/budget readbacks and strict exit remain required. No full-task result
is claimed beyond the single development pair above; stable acceptance stays OPEN.
