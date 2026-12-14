[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_service_lifecycle.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](native_service_lifecycle.zh-CN.md)

# Native Service Lifecycle

Development-only, opt-in shutdown work. This does not change motion planning,
physical success thresholds, or promote v1.1.0 to stable.

## Observed Faults and Scope

The installed MoveIt 2.12.4 entry point crashed on shutdown in
`rclcpp::Executor::~Executor()`. A separate GDB run of the initial entry-point
fix exposed `rclcpp::CallbackGroup::~CallbackGroup()` during controller-manager
node destruction. Both physical tasks succeeded, but strict shutdown failed.
The original failed attempts remain source-bound and must not be pooled with
future healthy runs. Upstream reports describe related shutdown crashes;
our diagnosis is based on local GDB evidence, not an assumption that every
upstream issue has the same cause. See [upstream issue](https://github.com/moveit/moveit2/issues/3680).

Expanded local diagnosis identified the remaining default-node fault: its
expired service control block retained vtable address `0x7fffe04802e0`, inside
the recorded mapping of `libsequence_capability.so` (base `0x7fffe044d000`,
size `0x34978`). The loader trace showed that library finalized before the
node's callback group. This address is diagnostic-run-specific, not a portable
constant. The enabled Pilz sequence capability had been omitted by the initial
core-only guard. The revised guard uses the original capability selection loop,
including global/pipeline additions and exclusions; it does not disable Pilz
or replace capability selection. See the retained diagnostic evidence below.

`move_group_lifecycle` retains the BSD-3-Clause MoveIt 2.12.4 entry point with
only an executor declaration reorder and plugin-library guards for the core
capabilities (including configured additional capabilities), configured planners,
request/response adapters and controller.
The guards outlive nodes and executors, then unload normally. No `_Exit`,
leaked process-lifetime allocation, crash-handler suppression, planning change,
or system-library replacement is used. The provenance file retains the
upstream URL/hash; a test reconstructs and hashes the exact original source.
The build refuses other MoveIt versions unless this target is explicitly
disabled with `-DPANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX=OFF`. Native-service runs
then require rebuilding a reviewed supported entry point.

The clearance server explicitly releases its monitor to break the shared-node
ownership cycle. Headless simulation can use the official
[`GzServer` entry point](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_sim/launch/gz_server.launch.py),
avoiding the shell/Ruby CLI wrapper. After terminal evidence is retained, the
runner sends `/server_control` a bounded `stop: true` request only in its own
isolated `GZ_PARTITION`, requires an unambiguous acknowledgement, and waits up
to five seconds for clean server exit before stopping the launch parent.
This is cooperative shutdown after the task, not a motion emergency stop.
Timeouts and signal escalation remain failures under the strict health gate.

## Reproduce

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation_cpp panda_manipulation
source install/setup.bash
python3 scripts/run_mtc_gazebo_smoke.py --native-services --require-clean-shutdown \
  --output-dir artifacts/runs/mtc_native_services/my_smoke
```

Without `--native-services`, the original service paths remain unchanged.
The native server path is headless; GUI launch retains the original CLI path
and must not be claimed healthy based on headless evidence. Add
`--debug-move-group` for explicit GDB diagnosis; that preserves inferior exit
status and records a longer diagnostic shutdown budget, not a release cohort.

`result.json` separates physical execution and shutdown health. Health requires
every launched process to exit cleanly, no native crash/stack/unload marker,
no unexplained escalation, and acknowledged cooperative stop when native
services are enabled. Clean-environment reproduction, broader physical safety
regressions and formal [v1.1.0 gates](releases/v1.1.0-acceptance.md) remain separate.

The [retained evidence](../artifacts/baselines/m2_native_lifecycle_20261001/README.md)
contains nine failed exploratory strict attempts, the final separate smoke,
and three frozen confirmations with 17/17 clean processes each. These remain
small development cohorts, not stable-release acceptance.
