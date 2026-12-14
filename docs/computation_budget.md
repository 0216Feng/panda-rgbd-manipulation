[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](computation_budget.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](computation_budget.zh-CN.md)

# Shared Cumulative Computation Budget

`shared_task_computation_budget_v1` is an opt-in, fixed 40 s post-admission
non-controller wall allowance. Default `none` preserves previous behavior. It
requires guarded controlled shared execution; Python also requires a single task
and Cartesian descent, while native retains the existing 40 s task-planning cap.

## Scope

Start immediately after fresh shared initial admission is validated. Charge
subsequent search, candidate checks, scene/FK/retiming calls, callback work,
measurement/quiet waits and recovery. Exclude only an admitted controller-call
lifetime: client setup/discovery, acceptance, result and any existing bounded
cancellation observation inside that call. This is wall accounting, not CPU
profiling. Final report serialization and the external physics/home observer
after the task terminal are outside the allowance.

Python uses a steady-clock watchdog and admission checks. MoveGroup requests
must be plan-only and their requested planning time is clipped to the actual
remaining balance. Read-only continuations after observed exhaustion are dropped;
SDK cleanup callbacks remain on original futures. Controller admission is closed
before a new send. Original service futures are unwrapped for pending-request
removal; controller result retrieval is cached once, preserving the actual SDK
status/result and existing cancellation interface.

Native checks the same allowance at task/controller boundaries and clips initial,
calibrated-suffix, recovery-retreat and recovery-retry task timeouts to remaining
balance (retreat retains its lower 10 s limit). The budget object survives legacy
metric/history resets, so recovery cannot grant another 40 s. Each backend keeps
its original controller execution timeouts, cancellation/terminal proof and
physical thresholds unchanged.

This is an admission/accepted-result limit, not hard real-time CPU preemption or
an emergency stop. Python watchdog scheduling may be late; native solvers return
cooperatively. Late work may finish, but cannot admit another controller command
or promote a terminal budget failure to success. An already admitted controller
goal remains governed by its existing ownership and cancellation protocol, not
this computation watchdog. Unresolved controller waits remain explicit in failed
evidence, never fabricated as successful terminal confirmation.

## Evidence

Record original monotonic transitions, charged balance, controller wait pairs,
request-completion flags, exhaustion and terminal state. Replay integrates active
intervals, excludes paired waits, rejects resets/overlap/late admission and binds
successful waits to append-only native controller history or Python arm/hand
command counts. Request completion is not a physical-success assertion; existing
independent action, scene, timing and physics validators still apply.

The first prototype's four weak-reference wrapping failures and subsequent
colcon duplicate-package failure are retained. Failed source was snapshotted
after the unit failure and before repair, with per-file SHA and explicit timing
scope. `artifacts/COLCON_IGNORE` prevents evidence/source snapshots from becoming
workspace packages. Colcon must list only the two production packages.

Software prerequisite: 2988 Python +317 C++ =3305 distinct passing cases; nineteen
CTest wrappers and focused repeats are not additional cases. Fake-clock refusal
tests are unit evidence, not real-time physical fault acceptance.

## Declared Integration Matrix

After a clean source commit, run exactly two serial fresh worlds without debugger
or injection: native measured calibrated suffix, then controlled Python owned
calibration, both with the new budget explicitly enabled. Retain the same frozen
RGB-D snapshot, initial admission, nominal geometry, shared hand/contact/final
timing, v2 paired FK, upright bias, measured recovery, physics/trace/rotation,
independent home and strict exit. Outer native/Python bounds stay 240/300 s; those
different outer bounds are disclosed, not claimed matched by this new allowance.

Preserve every terminal, budget rejection and lifecycle failure. No replacement
runs. Missing task/result, Stop acknowledgement or owned cleanup stops the matrix;
a failed terminal with confirmed cleanup stays failed and the next declared case
runs. Require actual nonreset budget trace, controller-wait binding and complete
independent task/physics/home/exit for any successful capture.

This aligns a cumulative allowance, not the number/cost of planning calls, stage
attempt counts, Python/native transaction shapes or all end-to-end deadlines.
Do not rank frameworks or close formal reliability/safety/quality gates from two
integration samples. Actual exhausted-budget physical stop, measured recovery
cohorts, remaining policy alignment, carrying rotation, custom OMPL quality and
clean reproduction remain open before stable v1.1.0/M2 acceptance.

## Observed Outcome

The source-bound archive
retains two complete nominal SUCCESS captures. Charged native/Python wall times
are 4.671/17.208 s with 11/20 controller-call exclusions bound to actual histories.
3305 software cases pass; weak-proxy and duplicate-package failures remain with
the failed source snapshot. Neither run exercises recovery or exhaustion, and
cancellation/endpoint observer scopes are not declared identical. Validate these
runtime fault/recovery boundaries next; no ranking or formal gate is accepted.
