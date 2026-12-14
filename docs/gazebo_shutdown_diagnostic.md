[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](gazebo_shutdown_diagnostic.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](gazebo_shutdown_diagnostic.zh-CN.md)

# Gazebo Cooperative Exit Diagnostic

The previous owner-calibration matrix
retains a native-off capture failure: task/physics/home succeed, but acknowledged
Stop does not terminate gzserver; SIGINT/SIGTERM escalation ends in SIGKILL.
Thread wait channels alone do not establish the cause.

`run_mtc_gazebo_smoke.py --native-services --debug-gazebo` now opts into GDB on
the official native `gzserver` only. Default paths and five-second cooperative
exit observation are unchanged. The debugger preserves ASLR, disables online
symbol downloads and returns its child's status. One debugger target is allowed;
the CLI-wrapper and GUI paths are not covered.

After normal task and independent terminal observation, send the same isolated
partition Stop request. If exit is unconfirmed, verify the debugger's owned
process group, executable, exact script and debuggee, then the inferior's parent,
process group, start ticks and executable. Use pidfds, never an unverified numeric
PID, to interrupt GDB, snapshot all threads/shared libraries and kill only its
selected inferior. Bound snapshot observation to five seconds and subsequent
inferior exit observation to two seconds. Parent cleanup remains unchanged;
verify the separately grouped inferior's exit after it as well.

Any killed/unclean diagnostic remains FAILED. Even clean instrumented captures
are diagnostic evidence, not a formal reliability cohort or a binary fix.

## Declared Development Matrix

After software checks and a clean source commit, run exactly three fresh worlds
serially: native calibration off, native calibration off again, native measured
calibration suffix. All three use the existing controlled RGB-D snapshot,
initial admission, nominal geometry, shared hand/contact/final timing, upright
bias, measured recovery, physical trace, rotation, home and strict shutdown.
No force/source injection; native total bound stays 240 s. No replacements.

Preserve every failure and debugger error. Missing task terminal, missing Stop
acknowledgement or unconfirmed owned-group/inferior cleanup stops the declared
matrix; a terminal failed capture with confirmed cleanup is retained and the next
declared case proceeds. A complete stack may support a new causal hypothesis;
clean exits without a stack do not prove the intermittent fault fixed. Do not
change motion, physics, timeouts or release gates based on diagnostic outcomes.

## Observed Outcome

The source-bound archive
retains three complete SUCCESS captures, each with actual server debugger
activation, independent physics/home and 19/19 clean nodes. No hang or stack was
observed; the timeout snapshot branch has unit coverage only. Software checks
pass 3235 distinct cases. The earlier untraced failure is unchanged, with no
binary fix, causal reliability claim or stable gate closure. Keep diagnostics
available; next align measured-FK calibration sampling and planning/recovery
budgets before formal matched cohorts.
