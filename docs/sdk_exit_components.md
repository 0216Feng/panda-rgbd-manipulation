[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](sdk_exit_components.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](sdk_exit_components.zh-CN.md)

# SDK Exit Components

The older untraced SDK shutdown failure remains FAILED. Startup-GDB and post-stop
attach diagnostic pick cohorts did not reproduce it; clean instrumented exits do
not establish a fix. This experiment isolates components without manipulation,
instead of substituting another small green pick sample for causal evidence.

The 1.0.22 [upstream server source](https://github.com/gazebosim/ros_gz/blob/1.0.22/ros_gz_sim/src/gzserver.cpp)
destroys its server before shutting down the ROS context. This order is an
investigation hypothesis, not installed-binary root-cause proof. Actual SDK
executable, package versions and loaded ROS library identities are recorded.
An unsourced `ldd` lookup is not treated as a missing dependency diagnosis.

## Declared Matrix

The [machine protocol](protocols/sdk_exit_components_v1.json) declares exactly
three `sensors_only` and three `robot_idle` fresh worlds, alternating profile-first
order. Source is committed before execution. No retries or replacements.

- Sensors only: official SDK plus the existing bridge and unchanged RGB-D world.
- Robot idle: existing Gazebo control launch, native backend, GUI disabled,
  `move_to_ready=false` and `run_gripper_test=false`; no MoveIt or task manager.

Both use world SHA `4ec0d0655175adbd74f6203c230cc47f0ae76a474d40a4589f745496606b3edd`.
Within 60 s, require at least five nonempty, advancing clock/image/point receipts
with <=.5 s receipt age. Robot idle additionally requires complete finite arm/
finger positions and all three controllers observed active via a read-only query.
Then observe 20 steady-clock seconds. Initial settling is measured, not claimed
as commanded motion or precision control. Point geometry/vision accuracy is not
assessed. No action client or command publisher is created by the collector.

The observation freezes before cleanup. Active owned SDK maps, executable, parent,
group, start ticks, owner and partition are verified; loaded ROS library files
are hashed. Preserve original partition-local Stop, five-second exit wait and
bounded owned cleanup. Only an unconfirmed exit triggers the existing verified
attach. Its five-second snapshot bound remains unchanged; partial timeout output
is retained as PARTIAL, never a complete stack or clean exit. No global ptrace
change. No startup debugger, force, planner or motion-parameter change.

Retain every case and its original terminal. Missing result, Stop acknowledgement,
SDK ownership/maps, verified owned cleanup or changed source/runtime halts the
matrix. An unclean SDK exit with verified target termination and owned cleanup
remains FAILED but can precede the next declared diagnostic case. Readiness/dwell
failures are not successful shutdown qualifications. All results remain observer-
interfered diagnostics, not manipulation, reliability, cancellation, or stable
v1.1.0 acceptance. Interpret any stack before selecting a causal patch.

## Recorded Outcome

All six declared worlds
complete activity/dwell/clean exit; maps verify no control plugin in sensors-only
and its presence in robot idle. No hang or stack is captured. This short-window
negative evidence does not exclude the plugin or repair the old untraced failure.

Original mixed arm/finger delta metadata is invalid and excluded from the derived
summary, with raw values/verdicts retained. A separate software-only correction
splits arm rad/finger m and returns null when unobserved; 3334 full Python cases
pass, without replacing/repeating the six original-source worlds. Full graph,
post-task action/request lifetime and longer duration remain hypotheses to test.
