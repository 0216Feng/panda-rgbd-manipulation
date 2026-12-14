[English](bounded_hand_effort.md) | [简体中文](bounded_hand_effort.zh-CN.md)

# Bounded Hand Effort Component

`bounded_hand_effort_3n_v2` is a command-construction component, not yet a normal
pick policy or a measured force controller. The original shared waveform stays
unchanged. V2 keeps target positions/tolerances but changes the first reference
and timestamps: a fresh controller reference at time zero, final target at 2 s.

The separate waveform ramps from a previously acknowledged feedforward command
(0 or -3 N per prismatic joint) to -3 N on close, or 0 N on open. Both negative
efforts close the oppositely directed finger axes. Release starts from the held
feedforward and ramps it out. No force estimate is substituted for feedback.

JTC's effort-only interface adds trajectory effort to PID output. Installed
4.39.0 retains the final point after successful completion. These are controller
semantics, not evidence of an actual holding force in this project.
[Official documentation](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html),
[versioned source](https://github.com/ros-controls/ros2_controllers/blob/4.39.0/joint_trajectory_controller/src/joint_trajectory_controller.cpp#L1888-L1897).

Adding -3 N to an unchanged +/-20 N PID output would exceed the original total
limit. The separate configuration therefore reserves headroom by reducing only
the PID output clamp to +/-17 N. P/I/D, geometry, friction and 20 N hardware
limits are not increased. Both languages expose the same command/specification;
the base controller YAML is not edited. Runtime admission retains spline,
closed-loop control and measured controller initialization. The zero-time first
point bypasses implicit pre-point effort seeding from total output. Its position
is the freshly acknowledged reference, constrained within the original 4 mm
measured endpoint tolerance; this preserves reference/effort continuity. It is
not the legacy measured-first-point waveform. Unadopted v1 is not runtime-admissible.
[Trajectory semantics](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html).

Before runtime adoption, adapters must verify exact controller version, active
effort-only interfaces, model limits, effective parameter readback and fresh
feedback; bind previous reference/effort to acknowledged history; audit the
reference-to-measurement envelope in the current contact phase; and observe the actual
controller reference/output during post-success holding and release. Output
effort is not contact-pressure sensing. Transport/action failures stay failures.
New physical grasp/place/home and stop trials remain required. Component tests
alone award no manipulation, force-regulation, reliability or release pass.

4.39.0 does not publish `reference.effort` in its state topic. A separate observer
reconstructs the held command from output minus the configured saturated PID,
requiring control_toolbox 4.10.0, zero integral/velocity feedforward/deadband and
the observed gains/clamps. This is explicitly derived command evidence, not
direct feedforward or contact-force measurement. Raw p/v/error/output, both
clocks, missing data and the complete one-second holding window remain checked.
[JTC state publisher](https://github.com/ros-controls/ros2_controllers/blob/4.39.0/joint_trajectory_controller/src/joint_trajectory_controller.cpp#L1342-L1372),
[PID implementation](https://github.com/ros-controls/control_toolbox/blob/4.10.0/control_toolbox/src/pid.cpp#L307-L413).

## Isolated SDK Probe

After building the workspace, the explicit development-only entry is:

```bash
python3 scripts/run_bounded_hand_effort_probe.py \
  --sensor-implementation serialized --sensor-binding absolute_sdf \
  --output-dir artifacts/runs/CHOOSE_A_NEW_EFFORT_PROBE_DIRECTORY
```

The collector creates a loopback-only, owned Gazebo instance. The child reads
active interfaces and effective parameters, reserves PID headroom, exercises
close/hold/open/release without arm motion, and restores the original clamps.
The independent reader checks actual ROS goals, raw telemetry, terminal-bound
holding windows and mapped SDK libraries. Existing SDK interaction v1 is unchanged.
The entry remains unqualified until an actual source-bound capture passes; do not
run the child against a hardware controller or interpret empty-hand success as
a grasping result. Normal pick execution does not enable this profile.

## Full-Task Envelope

`hand_reference_feedback_envelope_v1` constructs the measured-to-reference-to-
target union at <=1 mm per finger, preserving all seven arm coordinates. It
requires the same finite inputs and <=4 mm reference/feedback admission. Python
and C++ include exact endpoints and retain both finger trajectories separately.
This supplies samples, not collision clearance or execution approval: the task
adapter must check every sample against the actual current contact-phase scene,
then reject changed feedback/ownership before dispatch. No old hand audit is
silently substituted.

## Task-Owned Configuration

`task_owned_hand_effort_configuration_v1` provides asynchronous active-controller,
parameter/readback, atomic reservation and restoration transactions through the
task's existing bounded RPC helper. RPC work is admitted to the unchanged task
computation budget, never hidden as controller execution. Stopped/invalidated
generations cannot continue from late replies, but an acknowledged late parameter
write is still recorded. Restoration requires fresh stationary zero-feedforward
evidence and confirmed terminal actions. Otherwise the reserved limit remains;
the owned SDK must be stopped rather than restoring 20 N while holding -3 N.
This configuration component sends no motion goals.

## Opt-In Python Task Adapter

`shared_hand_effort_execution_v2` connects this contract to the Python task's
existing owned hand-action path. It is development-only and is not the default
or an alias for the frozen v1 acceptance profile. It requires one-shot physical
execution, owned arm deadlines, shared numeric limits, the cumulative computation
budget and owned payload contact phases. Native task execution is not integrated
with this policy yet; the shared C++ command builder alone is not runtime parity.

Before each hand command, the adapter reads the active controller and effective
parameters, checks the measured/reference/target collision envelope, then
rechecks the reference and acknowledged contact owner before dispatch. A strict
successful action and measured endpoint are followed by at least one simulation
second of raw controller holding evidence, within the original five-second
endpoint deadline. Only then may the next task step run. Held feedforward is
also monitored during arm motion. Stale, changed, missing or out-of-bound data
fail closed; they do not authorize a retry or promote an aborted action.

The independent task reader reconstructs raw telemetry and checks actual goals,
unique UUIDs, action/hold clocks, envelope samples, acknowledged scene ownership
and the exact reservation/restoration sequence. Original +/-20 N PID clamps are
restored only after stationary zero-feedforward evidence and terminal actions.
Unresolved or held effort retains the +/-17 N reservation until owned SDK Stop.
Startup `WAITING` publications are nonterminal and do not finalize this session;
cleanup is admitted only for task `SUCCESS` or `FAILED`.
The CLI requires explicit `--gripper-execution-policy shared_hand_effort_execution_v2`
in addition to its guarded task options. New full-task physics, stop validation,
matched native implementation and formal acceptance remain pending; unit tests
and empty-hand SDK observations do not establish object-grasp reliability.

Controller-state ordering conflicts retain the previous and incoming raw
messages, both receipt times, ROS observation time and mode before failure.
Nonfinite raw fields are explicitly labelled, not replaced with zero. Only the
first conflict pair is retained in a failed session. Reordering or changed data
at an identical stamp still fails closed; diagnostics alone do not establish
that a duplicate is benign or repair the controller's clock behavior.
