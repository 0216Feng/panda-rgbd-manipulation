[简体中文](README.zh-CN.md)

# When a scene update never reaches the planner

The fixed layout exposed two startup problems in the December 13 Gazebo batch on `6fcb672`. Of 160 planned tasks, 6 passed, 2 failed and 152 remained unrun. The batch stopped after the native process crash invalidated the integrity check. All 18 process scopes and both original failures remain in the record.

## Python received acknowledgements without a usable scene

On `fixed.nominal.01.python`, the publisher acknowledged two refresh requests at 27.90 and 82.87 ms. The monitor revision stayed at zero. The first loaded transfer exhausted the 150 ms window before an authoritative scene read could start. No command was sent for that segment. The task failed and the processes shut down cleanly. The records do not establish where delivery failed.

On `581ee26`, the planning pipeline waits for a full static scene on the same subscription used during transfer. It can recreate that subscription once within the existing five-second startup window. A service acknowledgement alone cannot permit planning. The transfer retains its own 150 ms check.

| Subscription generations with callbacks withheld | Elapsed time (ms) | Startup outcome |
| ---: | ---: | --- |
| 0 | 60.14 | READY |
| 1 | 440.18 | READY |
| 2 | 5000.15 | REFUSED |

The local test deliberately withheld consumer callbacks from a running MoveGroup publisher. It issued zero controller goals. The final row records when refusal was observed after timeout. These three cases establish behavior under controlled loss. They cannot estimate how often the problem occurs naturally.

## The native controller helper crashed during startup

On `fixed.nominal.04.native`, MoveGroup aborted with an invalid parameter value for `qos_overrides./clock.subscription.durability` before the first guarded request. Isolated startup reproduced the exception. The controller helper switched from wall time to simulation time during initialization. Commit `1b4ee65` supplies the clock setting when the helper is constructed. All 12 isolated launches completed and six direct checks confirmed the clock setting and volatile durability.

The [evidence record](evidence.json) links the original results, program revisions and control measurements. These tests earn no formal credit. The observations apply to simulation only.
