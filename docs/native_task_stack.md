[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_task_stack.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](native_task_stack.zh-CN.md)

# Owned Native Task Stack Diagnosis

The calibration repair matrix
stopped after a native calibration-off task produced no terminal within 240 s.
MoveGroup logged lift completion, but that does not prove the task client consumed
its result. No blocking stack was captured and the cause remains unproven.

Opt-in --debug-native-task wraps only the native MTC executable in the tracked
GDB command script. It requires native simulation and cannot share the MoveGroup
debugger option. Default execution, compiler flags and control/planning/source
deadlines are unchanged. GDB 15.1 and Linux pidfd APIs were checked locally.
Automatic debuginfod downloads are disabled. The Release binary is not stripped;
optimized frames may still lack local variables or precise source-line information.

## Scope and Ownership

The debugger preserves normal child exit codes. If the runner lacks a task
terminal at its original deadline, snapshot the owned task before stopping peer
nodes: GDB intercepts SIGINT without forwarding it to the native signal handler,
prints every thread's backtrace (up to 32 frames), then kills its selected inferior.
This is instrumented diagnosis, not a read-only normal execution or safety-rated
stop. Missing task/physics evidence stays FAILED regardless of stack availability.

GDB creates a separate inferior process group. Verify the debugger's launch PID,
owned group, executable and exact command, then the inferior's parent, executable,
group and startup tick. Use pidfds, never an unverified bare numeric PID. Snapshot
wait is bounded at 5 s; an unexited verified inferior is killed through its own
pidfd and observed for up to 2 s. Post-cleanup independently checks the recorded
inferior, including PID reuse. Whole-launch health requires that exit proof too.
Missing identity/pidfd support fails diagnosis without broadening signal targets.

Three actual isolated fixture modes verified success exit 0, failure exit 7 and
interrupted wait exit 255 with a complete stack and confirmed inferior exit. An
additional ROS launch fixture verified the actual prefix/group topology without
ROS nodes, Gazebo or controllers. These are tool verifications, not manipulation
or reliability samples and not extra software cases. The initial two fixture
descriptor-assertion failures remain; their test setup was corrected without
relaxing production identity checks.

Initial diagnostic-source software prerequisite: 2850 Python +303 C++ =3153 distinct passing cases.
Seventeen CTest wrappers, focused repeats and debugger fixtures are not added again.

## Frozen Diagnostic Protocol

After a clean source commit, run at most three serial fresh native simulation
worlds with calibration off, original shared final arm timing, upright cost bias,
shared initial admission/geometry/hand/contact, measured recovery, home,
physical pose trace and rotation checks. Reuse historical snapshot
afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519 without reacquisition
or restamping. No injected force/source faults or threshold changes. Keep the
native 240 s runner deadline and all original task/controller deadlines.

Stop at the first captured stack, missing task terminal or unconfirmed cleanup.
A completed failed task with confirmed cleanup and no stack stays failed and may
be followed by the next predeclared case. Keep every attempted case and identify
unstarted cases. If three cases finish without reproducing the block, say so:
no fourth replacement attempt or claim that the hang is fixed. Instrumentation
can alter scheduling; do not pool these runs with ordinary physical cohorts or
rank planner/framework performance. Inspect actual stacks against the installed
source before choosing a lifecycle fix.

The original stopped matrix is never resumed/regraded. Native hang resolution,
Python owned-attachment calibration matching, carrying rotation, formal safety/
reliability, custom OMPL quality and v1.1.0/M2 stable gates remain OPEN.

## Launch Integration Repair

The first diagnostic source 3122a3af6dad061ece69828b9c8dc6fdc0024590 completes
one physical task but its diagnostic capture remains FAILED: the nested MTC
Node explicitly supplied an empty prefix, overriding the requested global GDB
prefix. No inferior identity was recorded, so strict cleanup verification
correctly stopped the matrix. The remaining two cases were not run.

Repair uses None when the existing planner debugger is off, allowing explicitly
requested global prefix inheritance without changing ordinary control or the
existing planner-debugger mode. launch_ros labels a globally prefixed Node as
gdb rather than the native executable; accept either launch label only while
still verifying the exact debugger command, owned group, inferior parent/path/
group/start tick and both pidfds. Debugger-wrapper exit is a separate recorded
role. A real launch_ros Node fixture with no ROS runtime now verifies this path.
Its earlier naming-related verification failure remains preserved too.

Repair software passes 2853 Python +303 C++ =3156 distinct cases. After its new
clean source commit, start a separate maximum-three diagnostic matrix under
the same input, bounds and stop rules. Do not resume or regrade the first matrix.

## Bounded Outcome

The frozen diagnostic archive
keeps first-source activation failure and all three repair cases. Repair cases
1/2 complete; case 3 passes task/physics but fails GDB exit with a debug-register
No-such-process error. No original missing-terminal hang or blocking stack was
reproduced, no fourth case ran, and native hang resolution remains unproven.
