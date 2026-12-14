[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](controller_readiness_transport.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](controller_readiness_transport.zh-CN.md)

# Controller Readiness Transport Contract

The six lifecycle controls
did not exercise query timeout. `controller_readiness.hpp` now contains the exact
function used by the native task and its C++ transport tests. No test-only timing
parameters, ROS parameter overrides or alternate production algorithm exist.
The task serializes the emitted records and sets `controllers_active_verified`
only after the function returns. Other motion and physical limits are unchanged.

The original deadlines remain: service discovery 5 s, readiness 20 s, one reply
min(1 s, remaining readiness), backoff 100 ms and at most 200 reads. A timed-out
request is removed before retry. All three exact required names must be active
in an actual current reply. A previous delayed active reply cannot approve a
later inactive response. This is readiness gating, not a safety-rated stop.

## Seven Real ROS Transport Tests

Tests run the same compiled function against isolated, deferred-response
`ListControllers` services on private test endpoint names. Separate spinning ROS
nodes use actual middleware transport and fixed production deadlines. They never
create controller actions, send arm/hand goals, or connect to the production
`/controller_manager/list_controllers` endpoint.

1. Actual active response permits readiness.
2. Missing/wrong hand controller names reject until an exact active response.
3. First active reply delayed 1.3 s times out and is removed; second inactive
   reply rejects; only third current active reply passes. No pending requests remain.
4. Actual response silence exhausts the original 20 s; every timed-out request
   is removed and readiness never returns successfully.
5. Persistent inactive replies cannot extend the original 20 s deadline.
6. Service absence exhausts only the original 5 s discovery budget.
7. Context shutdown cannot approve readiness or leave client requests pending.

Six additional invalid-client unit cases reject null replies, future/request
exceptions, unavailable service, stopped context and invalid futures. These are
not middleware/physical samples. CTest wrappers, focused runs and repeats do not
increase the distinct test count. Original intermediate failures stay archived.

## Frozen Integration Recheck

After full regression and a clean source commit, run exactly one native and one
Python serial fresh-world physical control, both with shared final arm timing,
upright cost bias, shared initial admission/geometry/hand/contact, measured
recovery, home, physical trace and rotation readback. Reuse immutable snapshot
`afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519` without acquisition
or restamping. Native/Python total budgets remain 240/300 s. No disturbance,
threshold change or replacement attempts.

Keep each observed terminal result. Stop without restarting on missing task
terminal/result, missing Stop acknowledgement or unconfirmed owned cleanup.
A terminal failed capture with confirmed cleanup remains failed and the next
predeclared case runs. Both shared timing proofs and full physical/home/clean-exit
checks are required, but this small integration recheck is not formal reliability.
Payload calibration, planning/search/recovery policy matching, carrying rotation,
Gazebo hang root cause, custom OMPL quality and formal v1.1.0/M2 gates remain OPEN.

## Observed Outcome

Source-bound results:
3084 distinct software cases pass, including seven real transport cases and six
invalid-client unit cases. Both declared shared-timing physical controls pass
complete physics/home/clean exit. The initial structural assertion failure is
retained. Timeout behavior is verified at the component boundary, not as a
complete physical fault cohort; matching, stability and stable gates stay OPEN.
