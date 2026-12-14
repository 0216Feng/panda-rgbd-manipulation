[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](execution_policy_inventory.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](execution_policy_inventory.zh-CN.md)

# Execution Policy Inventory

2026-10-14 inventory, before bounded repeated cohorts. The authoritative prior
measurements are the four numeric-limit captures
at source 8cea5e8. This document describes source/configuration differences, not
an empirical framework ranking. Do not reinterpret earlier cohorts as equivalent.

| Area | Matched Inputs or Verified Scope | Remaining Difference |
| --- | --- | --- |
| Robot, world, initial state | Shared URDF/SRDF, SDF, measured nine joints and initial scene admission | Runtime ownership and transaction boundaries differ |
| Perception | Same frozen markerless RGB-D center with fresh initial live guard and known upright prior | Recovery/calibration explicitly use Gazebo translation truth; not visual 6D |
| Grasp candidates | Same shared palm poses/IDs and upright bias | Python screening/ordering versus MTC alternatives and graph search |
| IK and goal constraints | Same arm/hand frame and task geometry | Native grasp ComputeIK allows 12 solutions at minimum distance .2, place 16; Python request-local IK/branch flow is not an equivalent invocation count |
| Pose goals | Measured numeric-profile Python position sphere radius .01 m and initial orientation tolerance .35 rad | Native connects IK-generated joint states; internal SDK default goal tolerances are not independently captured by the numeric recorder |
| Planning limits | RRTConnect, attempts 1 per OMPL call, cap 5 s, scales .15, original cumulative 40 s, one measured recovery, outer 240 s | Invocation counts, search ordering and post-processing architecture differ |
| Planning fallback | Bounded and charged to the original allowance | Python invalid-plan retry 2, recovery OMPL retry 1, home planning retry 3, position-only pre-grasp fallback and optional release OMPL fallback; native uses MTC graph solutions/retry/suffix tasks |
| Task stages | Full pre-grasp, approach, physical close/probe/lift, transfer/descent, release, retreat and home | Python may execute alignment/staging/recovery substeps; MTC includes planning-scene stages and preplanned task graph |
| Contacts and calibration | Same explicit phase permissions, measured paired-FK and 20 mm calibration envelope | Python request-local prediction/owned target update versus native attached suffix; re-observation counts differ |
| Final motion | Shared TOTG parameters, phase scales, dense collision audit and approved/sent trajectory binding | Controller wait lifetimes and endpoint observations are not identical |
| Hand actions | Shared goals, waveform, tolerances, strict result and endpoint rules | Original physical cancel probes are separate source-bound samples, not a matched formal fault cohort |
| Arm actions | Native already uses acceptance/result waits 5/60 s | Python gap addressed by new opt-in owned deadline profile; native/Python physical arm-stop and late-acceptance fault parity remains OPEN |
| Budget exclusion | Controller-call waits excluded, one original ledger survives recovery | Python excludes through original result callback; native excludes through task-thread cancellation observation, so cancellation-tail charging may differ |
| Outcomes | Independent lift, upright placement, error, post-terminal home, trace/rotation and strict clean exit | Protocol success is not physical stop; finite sampling is not continuous collision/contact proof |

The Python values above come from the retained actual numeric-profile task result,
not defaults inferred from parameter declarations. Native IK limits come from
configure_task/configure_place_tail in mtc_manipulation_smoke.cpp. Python retries
and constraint construction are in on_ompl_result, make_goal_constraints and
retry_or_fail_return_home in pick_plan_pipeline.py. Controller ownership/deadlines
are in send_controller_goal_impl and the new arm_action_deadlines.py.

## Comparison Boundary

Compare whole-task descriptive outcomes under declared inputs and report all
differences. Do not label planning-time or success-rate differences as an isolated
OMPL/Python/MTC algorithm effect. IK, search, fallback and transaction policies
would need a separate controlled ablation or additional alignment for that claim.
Use exact-source fresh-world repeats, retaining every attempt and failure, after
normal and actual-recovery regression of the new arm deadline policy. Freeze sample
counts/thresholds before formal fixed/random/obstacle and safe-stop cohorts.
This inventory does not close any formal acceptance gate by documentation alone.
