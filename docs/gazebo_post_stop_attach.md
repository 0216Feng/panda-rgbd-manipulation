[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](gazebo_post_stop_attach.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](gazebo_post_stop_attach.zh-CN.md)

# Gazebo Post-Stop Attach

The three Python captures with startup GDB exited cleanly without a hang/stack;
they do not prove the untraced intermittent issue fixed. This separate opt-in
diagnostic avoids an attached debugger during the task. Default paths are unchanged.

--attach-gazebo-on-shutdown prefixes only the pinned official SDK server with a
small exec wrapper. It verifies the capture owner is an actual ancestor, grants
only that process and descendants process-scoped PR_SET_PTRACER permission, logs
PID/group/start ticks/SDK hash, then execs the original SDK arguments. It does not
change global ptrace policy, physics, sensor configuration, motion or deadlines.
Startup-GDB and post-stop-attach modes are mutually exclusive.

Only after acknowledged Stop fails the original five-second exit deadline, verify
the marker, owner/parent/group, start ticks, SDK executable/hash and isolated
transport partition. Open a pidfd, SIGSTOP the verified still-live SDK target and
require stable stopped identity before GDB attaches. Capture threads/libraries
within five seconds, detach, and terminate only the verified frozen target through
its original pidfd. Unverified identities receive no signal. Preserve original
unclean-exit FAILED regardless of stack completeness or later disappearance.

The integration test uses an owned minimal SDK world to verify permission survives
exec and attaching/cleanup work; it is not a robot-motion or shutdown-cause test.
All real diagnostic captures are flagged observer interference and excluded from
formal reliability and matched uninstrumented comparisons.

## Declared Matrix

After complete software verification and a clean commit, run exactly three new
serial Python normal pick worlds with post-stop attach permission, the same frozen
RGB-D input, shared geometry/contact/hand/FK/numeric/retiming/clearance/40 s budget,
owned arm execution, home/trace/rotation, 240 s outer limit and strict cleanup.
No startup debugger or force/source/budget fault. No replacements. Retain every
terminal. Missing task/result, Stop acknowledgement, owned cleanup, verified exit
of a frozen target or changed runtime identity halts the matrix. Clean no-attach
results are diagnostics, not fixes. A stack must be interpreted before any causal
patch; service health, larger cohorts and stable v1.1.0 remain OPEN.

## Recorded Outcome

The three declared captures
complete task/physics/home/clean exit. No attachment or failed-stop stack is
triggered. Final committed Python source passes 3253 tests, including the actual
minimal SDK attach mechanism. This does not repair or regrade the older untraced
failure; larger cohorts and stable gates remain OPEN.
