[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](arm_action_deadlines.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](arm_action_deadlines.zh-CN.md)

# Owned Arm Action Deadlines

The source-bound development evidence
retains 3445 passing software cases and both declared complete physical regressions.
It distinguishes real local ROS transport timeout from moving-arm stop validation.

`owned_arm_action_deadlines_v1` is opt-in and default-off. It closes the Python
ExecuteTrajectory unbounded-wait gap; it is not whole-task policy equivalence.
Require the existing shared numeric limits, cumulative allowance, shared final
arm retiming and no dynamic replanning. Legacy behavior outside the profile is
unchanged. Collision/contact rules, physical thresholds and gripper goals are
not relaxed.

## Protocol

- Use a 20 ms steady-clock watchdog, including with paused ROS simulation time.
- Observe acceptance for at most 5 wall seconds. A late accepted handle receives
  at most one best-effort cancel; its stop stays unconfirmed and operator restart
  is required. Late acceptance is not verified cancellation evidence.
- After acceptance, wait at most 60 wall seconds for the original owned result.
  Only SUCCEEDED/status 4 and MoveIt SUCCESS/code 1 can continue. No endpoint
  promotion of an aborted/failed action, automatic retry or late-success promotion.
- On result timeout, cancel the owned accepted goal once. Observe return code 0
  with exactly its UUID within 5 seconds, then its CANCELED terminal within 5
  further seconds. A terminal may arrive before acknowledgement; delayed callbacks
  cannot restart these budgets. Reuse the original result future.
- Preserve the original timeout/failure, including when cancellation is confirmed.
  Block arm, hand and new task admission during unresolved/failed operations.
  External task termination defers final publication until bounded owned
  cancellation observation completes. It never issues a return-home command.

Cleanup callbacks use raw transport futures even if the computation-budget task
continuation guard has closed. Python's action result future is bound by its
original goal handle; unlike the native wrapped result, rclpy does not provide a
second result UUID field. A UUID acknowledgement and CANCELED status are protocol
evidence, not physical stationarity, emergency stop or a safety certificate.

## Verification and Declared Matrix

Pure tests cover boundary/late/denied/wrong-UUID/missing-terminal/transport cases
and the actual task entrypoints and deferred publication. Four local ROS action
transport cases cover success, rejection, late acceptance and actual 60-second
result timeout with cancelled terminal. ROS simulation time remains zero. The
test action server is not Gazebo or a moving robot. These are software cases,
not successful physical picks.

After complete software checks and a clean source commit, run two new serial
Python fresh worlds: one nominal and one sustained 3-second 8 N probe load. Use
the same frozen RGB-D snapshot and existing strict numeric/geometry/contact/
timing/FK/recovery/home/physics/rotation/cleanup policies, explicitly enabling
this profile and the existing 240-second outer deadline. No debugger, replacement
attempts or mixed old/new cohorts. A failed terminal is retained; missing terminal,
Stop acknowledgement or owned cleanup stops the matrix. Recovery is qualified
only if an actual failed probe leads to one successful recovery.

The native adapter already bounds arm acceptance/result at 5/60 seconds and
checks owned cancellation. Full arm-motion stop feedback and late-acceptance/
denial physical fault cohorts remain OPEN, as do the differences in the
[execution-policy inventory](execution_policy_inventory.md) and formal v1.1.0.
