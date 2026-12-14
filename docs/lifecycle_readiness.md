[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](lifecycle_readiness.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](lifecycle_readiness.zh-CN.md)

# Controller Readiness and Shutdown Diagnostics

The first shared arm timing matrix
retains a native controller-query timeout and a Python Gazebo shutdown failure.
Neither is retroactively regraded. The old log shows all three spawners activated
before the query timeout, but does not prove its transport-level cause.

Native readiness now polls within the existing 20 s wall deadline, with each
reply bounded by min(1 s, remaining budget). Both inactive replies and timeouts
back off 100 ms within that deadline; at most 200 reads are possible. Timed-out
requests are removed and their actual removal result retained. Record attempt,
elapsed time, outcome, and returned controller states. Motion still requires an
actual reply containing all three active controllers before the deadline.
Unavailable service, invalid reply, cancellation or deadline exhaustion fails
closed. No joint, collision, physical or controller execution limits change.

Gazebo Stop acknowledgement is not process-exit evidence. After the unchanged
5 s clean-exit observation budget, an unconfirmed Stop retains read-only Linux
thread wait channels. The unique server PID must match the runner's owned process
group and native `gzserver` executable; PID start ticks and executable are checked
again after collection. Up to 256 threads and 2048 characters per channel are
recorded, including missing/permission errors. Wait channels are not stack traces,
a root-cause proof or grounds to certify shutdown. Escalation and strict health
checks are unchanged. No installed Gazebo package is patched.

The installed ros_gz_sim 1.0.22 source joins a server thread and destroys the
server before ROS shutdown. This is a diagnostic lead, not an established cause
of this project's intermittent hang. [Official pinned source](https://github.com/gazebosim/ros_gz/blob/1.0.22/ros_gz_sim/src/gzserver.cpp).

## Frozen Development Recheck

After regression and a clean source commit, run exactly six serial fresh worlds:
native legacy arm timing and Python shared arm timing, alternating for three
repetitions. Both retain upright cost bias, the historical snapshot
`afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519`, shared initial
admission, nominal geometry, hand/contact policies, measured recovery, home,
physical trace and relative-rotation checks. Native/Python total budgets remain
240/300 s. No disturbances, threshold relaxation, fresh-input substitution,
failed-attempt replacement or cross-backend ranking.

All task terminals and cleanup outcomes stay in the denominator. A missing task
terminal/result, unconfirmed owned cleanup or missing Stop acknowledgement stops
the matrix without restarting it. A terminal failed capture with confirmed
cleanup remains failed and the next declared attempt runs. Record readiness
retries even when the complete capture passes. Six controls are a development
recheck, not a formal reliability study or proof of a shutdown repair. v1.1.0/M2
calibration, matched planning/recovery budgets, safety and release gates stay OPEN.

## Observed Outcome

The six frozen development controls
all pass physics/home/clean exit; 3071 distinct software cases pass. Native
read counts are 1, 1 and 15, including actual inactive-to-active readiness.
No query timeout or Gazebo hang was reproduced: those branches and a causal
shutdown/reliability improvement remain unproven. Prior failures are unchanged.
