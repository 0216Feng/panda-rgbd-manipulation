[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](owned_execute_trajectory.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](owned_execute_trajectory.zh-CN.md)

# Owned ExecuteTrajectory Capability

The separate development matrix
retains the legacy failure and verifies one repaired moving-arm stop and one
normal physical/home/clean-exit regression. This is not a formal fault cohort.

owned_execute_trajectory:=true is explicit and default-off. Only the legacy
ExecuteTrajectory capability is replaced. Planning, audits, retiming, controller
selection and MoveIt's trajectory execution manager (TEM) are unchanged. Use the
lifecycle-safe entrypoint and isolated sole-TEM-owner profile. Other capabilities
remain present: cross-capability ownership arbitration is not implemented or
certified. Do not run foreign execution commands concurrently.

The failed physical probe observed no timely cancel acknowledgement and a
SUCCEEDED result. The [2.12.4 upstream implementation](https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/move_group/src/default_capabilities/execute_trajectory_action_capability.cpp)
uses a mutually exclusive group, synchronously waits during execution, and does
not wire cancel to stop/CANCELED. This is consistent with the failure, not proof
that the installed binary is byte-for-byte the tag's source.

The server reserves one goal, rejects overlap and calls TEM's async execute API.
Completion updates a weak session, not a destroyed capability. Cancel checks the
active UUID and returns ACCEPT without waiting for trajectory completion. A wall
timer requests TEM stop once. CANCELED requires actual PREEMPTED completion and
a canceling goal state. Success after cancel becomes ABORTED/control failure,
never invented cancel proof. Unknown UUID cannot stop the active goal through
this server. No detached thread, custom trajectory engine, weaker collision
permission or forced successful exit is used.

TEM stop is still an SDK call, not hard real-time preemption. Clients retain
5/60 s acceptance/result and 5+5 s cancel deadlines; missing confirmation interlocks
the task. Destruction stops the admitted execution and releases the server.
Existing plugin-library guards are reused without changing pinned source identity.

Real ROS tests cover overlap, owned UUID/CANCELED, wrong UUID, success-after-cancel
rejection, unavailable manager and failed push, using a controlled backend rather
than a physical arm. The separate [moving-arm protocol](arm_motion_cancellation.md)
checks Gazebo behavior and finite stationarity. Keep all failures/source identities.
No hardware, emergency-stop, multi-client security or formal safety claim.
