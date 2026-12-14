[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_sensor_runtime.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](shared_sensor_runtime.zh-CN.md)

# Shared Sensor Runtime and RGB-D Source

The first recorded source
passes ten original matched observations, actual project SDK sensor maps with
zero TracerPid, no actions and strict exit. Python 3465 pass. This is one new
static control source, not complete normal-task or stable qualification.

The v4 SDK diagnostic
verified actual project-plugin loading and initial hand admission, but did not
qualify full pick/place tasks. The previously verified selection, environment,
canonical-map and derived-SDF helpers now live in `sensor_runtime.py`. The old
diagnostic interface delegates to them without changing its policies.

`capture_controlled_rgbd_snapshot.py --sensor-implementation serialized` now
defaults to explicit absolute SDF binding. Stock remains the default and keeps
the original world bytes unless absolute binding is requested. Geometry/camera/
physics and other XML fields remain checked separately from the plugin filename.
Only the SDK executable and selected sensor file are frozen here; this is not
an identity claim for every installed dependency.

The action-free acquisition has the unchanged 120 s bound and requires ten
original matched RGB-D pose/diagnostic observations. Existing header freshness,
input hashes, calibration, stable-pose and publisher rules remain. It retains the
latest ten valid observations when the three existing controller spawners have
finished cleanly, avoiding shutdown during initialization; this completion gate
is log evidence, not a new motion-admission RPC. No action client/publisher or
grasp task is added. Frozen-input replay is still explicitly not fresh detection
and orientation still comes from the known upright-box prior, not visual 6D.

Before Stop, a read-only owned SDK check requires one direct gzserver launch PID,
expected parent/process group/executable/partition, stable start ticks and zero
TracerPid before and after reading actual maps. Wrong/duplicate/deleted sensor
maps, changed SDK/plugin files and traced/stopped/dead processes fail closed.
It sends no signals, uses no debugger wrapper and grants no attach permission.

Source success now also requires Stop acknowledgement, the original five-second
cooperative SDK exit, clean launch health, no residual owned group, unchanged
files and no logged manipulation activity. The pre-existing direct-file log
transport is retained. A well-formed snapshot from a failed capture is not by
itself qualified input: use the source result/config/runtime evidence together.
The [declared first acquisition](protocols/shared_sensor_rgbd_source_v1.json) is
separate from all earlier diagnostic worlds. No full-task, repeated reliability
or stable gate is awarded by an acquisition. The normal backend collectors now
adopt shared selection/identity behind explicit flags; see [full-task integration](full_sensor_execution.md).
The first complete-task pair
passes development readbacks; repeated full-task/stable qualification remains pending.
