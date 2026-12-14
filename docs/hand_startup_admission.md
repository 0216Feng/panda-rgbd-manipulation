[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](hand_startup_admission.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](hand_startup_admission.zh-CN.md)

# Initial Hand Controller Admission

Source-bound v4 evidence:
all eight SDK worlds verify initial active admission and both hand goals. Four
candidate exits are clean; one stock SDK exit hangs and remains FAILED with a
complete native stack. Python 3431 pass, including seven isolated transport
fixtures. This does not award untraced full-task or stable-release qualification.

SDK binding v3
retains a close-goal rejection just before controller activation. An available
action server is not evidence of the controller's active lifecycle state.

The gripper smoke now polls the read-only `ListControllers` service before its
first close. It requires one unambiguous matching `active` entry, a query round
trip no longer than 1 s, observation age at most .5 s, an available action server,
and complete finite fresh two-finger feedback. Each poll is asynchronous and
bounded; late queries are removed and cannot supply admission. Polling uses a
steady clock inside the original 30 s startup deadline, not a new fixed delay.
No rejected action is retried. The measured-start .1 s / target 1.5 s waveform,
close .015 m / open .04 m, one-second pause, gains and tolerances are unchanged.

The actual first dispatch records the controller query identity/state/times,
original start/deadline, measured finger start and feedback ages. Readback binds
these to the first close trajectory. Invalid or partial JointState packets do
not refresh a mixed old/new start state. Either goal refuses stale/invalid start
feedback rather than sending an old state or throwing on missing fingers. Real controller failure after admission
still fails: the observation is not an atomic lock against later deactivation.

New diagnostics opt into `--require-hand-startup-admission`; old exercise
contracts remain readable without retroactive regrading. The new gate also
requires the default controller/service, original 30 s bound and simulated header
freshness. It does not upgrade the legacy acceptance/result/cancellation
transport or add per-open lifecycle admission. This is an initial-dispatch fix,
not a shared full-task gripper contract or physical-stop certification.

Local ROS transport fixtures expose an action server before activation, then
test delayed activation, never-active, slow-service and missing-service cases.
Only the delayed-active fixture accepts the two intended goals; the others must
finish FAILED with zero goals. Additional stale-before-open and rejection-after-
active cases must fail after one close request, without retry. Their endpoint feedback is simulated, not actual
Gazebo finger physics. Independent SDK-world regression is still required, and
v3's original failed row remains unchanged.

A paused-ROS-time/no-feedback fixture additionally requires timeout with zero
goals while the child's recorded ROS clock remains zero, verifying the steady
startup bound independently of simulated-time progress.
