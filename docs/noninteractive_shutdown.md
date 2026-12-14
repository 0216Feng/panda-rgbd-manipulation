[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](noninteractive_shutdown.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](noninteractive_shutdown.zh-CN.md)

# Programmatic Launch Shutdown

Recorded verification
retains the original failed source and all four transport cases. After the
forwarding repair, three sources and all six qualification tasks exit cleanly;
one task still fails the independent upright-placement check. Subsequent
pose-control development is reported separately under its own source commit.

The source collector, native task collector, strict Python task collector and
graph/scene checks send SIGINT to their owned launch parent. They explicitly use
`ros2 launch --noninteractive` so launch forwards the signal to its children.

In the installed Jazzy implementation, `ros2launch/command/launch.py` defaults
noninteractive mode to `not sys.stdin.isatty()`. In `launch/actions/execute_local.py`,
a shutdown caused by SIGINT forwards that signal only when the context is
noninteractive. Interactive launch expects the terminal to have signaled the
whole foreground process group already. A programmatic parent-only signal does
not provide that terminal behavior.

A hidden Windows/WSL background process can still have terminal stdin while its
stdout is redirected. The observed source-faab338 acquisition copied its log
correctly and stopped Gazebo, but its other launch children waited for SIGTERM.
That original acquisition remains FAILED. A separate real-launch transport matrix
reproduced the distinction with one disposable signal receiver:

| Launch stdin | Explicit option | Child signal | Strict shutdown |
| --- | --- | --- | --- |
| Pipe | Absent | SIGINT | Pass |
| PTY | Absent | SIGTERM after launch escalation | Fail |
| PTY | `--noninteractive` | SIGINT | Pass |
| Pipe | `--noninteractive` | SIGINT | Pass |

These transport checks issue no robot commands and do not count as physical
trials. Fresh source and physical qualification must verify the repaired collectors
before another complete random cohort.

The option changes signal forwarding, not ROS topic interactivity or GUI display.
The existing SDK Stop request, parent/group ownership checks, grace periods,
shutdown-health rejection and physical thresholds remain in force. The legacy
Python benchmark path still uses its original group-signal cleanup and does not
receive the new option. Direct installed-node probes do not invoke ROS launch
and need no launch flag.

See [random qualification](random_regression_runner.md) and the
[stable acceptance plan](releases/v1.1.0-acceptance.md).
