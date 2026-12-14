[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](node_owned_action_clients.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](node_owned_action_clients.zh-CN.md)

# Node-Owned Action Client Lifetime

A deterministic SDK-only interleaving on installed rclcpp/rclcpp_action 28.1.18
reproduces a component self-lock. The collector owns a temporary action-client
reference; the external owner releases its reference; collection then releases
the last reference under the callback-group mutex. The client deleter calls
NodeWaitables::remove_waitable and CallbackGroup::remove_waitable, re-entering
the same nonrecursive mutex. The collector's stack contains the complete chain.
The pinned [upstream callback-group source](https://github.com/ros2/rclcpp/blob/28.1.18/rclcpp/src/rclcpp/callback_group.cpp)
agrees with that lock scope. No installed SDK files are patched.

This establishes a real SDK lifetime risk used by the task's old per-stage client
creation/destruction pattern. It does not prove that every previous complete-task
missing-terminal incident had this cause: their blocking stacks were absent.

## Production Change

The native node owns one lazy-created arm client and one hand client. Requests
reuse the typed slot, which cannot silently change node or endpoint. The slot
uses a weak node identity to avoid a node ownership cycle. Task-thread-only
access follows the current serial task model; no new concurrency abstraction.

Stop/join the executor and remove the node before node destruction, as in the
existing main lifecycle. Clients therefore remain strongly owned throughout
callback-group collection and are destroyed outside that collection. Existing
goal acceptance/result deadlines, goal UUID validation, owned cancellation,
late-acceptance best-effort cleanup, planning/collision/physical limits are unchanged.

Actual commands retain per-slot creation/reuse records and an append-only,
bounded node-lifetime dispatch history. Recovery may clear the current execution
window, not this history. Replay checks its sequence and current command suffix;
normal complete tasks require both slots, scoped cancel/fault cases validate only
actually used slots without inventing arm creation.

## Component Evidence Boundary

The original temporary-client mode blocks and yields the same-thread
collect_all_ptrs -> client deleter -> remove_waitable stack. An ordinary retained
reference completes; its GDB wrapper still reports a debug-register exit error.
The same binary's untraced retained control exits 0. Original source bytes were
reconstructed from the recorded patch and SHA-verified against the captured
source identity, explicitly not claimed as a source copy taken at experiment start.

The updated SDK fixture uses the production owner implementation: temporary
reference still reproduces the risk, retained collection completes, and the
untraced retained case exits 0. GDB observer exit errors remain separate failed
observer outcomes. Fixture Debug builds are isolated from production Release
builds; no action server, action goal, robot or Gazebo is involved.

Software prerequisite: 2871 Python +309 C++ =3180 distinct passing cases.
Eighteen CTest wrappers and SDK fixture modes are not additional cases.

## Frozen Physical Recheck

After clean source commit, run exactly three serial fresh worlds without GDB:
native calibration off, native measured-attachment suffix on, Python existing
behavior. Retain guarded shared initial admission/nominal geometry/hand/contact,
upright cost preference, common final arm timing, measured recovery, home,
physical trace and receipt-aligned rotation. No injected disturbance or source
fault. Reuse snapshot afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519
without reacquisition/restamping; native/Python total bounds stay 240/300 s.

Retain all terminals and failures. Missing task/result, missing Stop
acknowledgement or unconfirmed owned cleanup stops the matrix, without restart
or replacement. A terminal failure with confirmed cleanup remains failed and
the next declared case runs. Verify actual arm/hand creation counts and reuse,
all existing timing/geometry/scene checks and independent physics/upright/home/
clean exit; the calibrated case also needs its actual replacement-suffix proof.

These controls test integration, not formal reliability or proof that all task
hang causes are fixed. Prior hanging/stopped cohorts and debugger errors remain.
Python owned-attachment calibration, carrying rotation, policy matching, formal
safety/reliability, custom OMPL quality and stable v1.1.0/M2 gates stay OPEN.

## Observed Integration Outcome

The source-bound archive
retains SDK self-lock stacks, both GDB observer failures and clean plain controls.
3180 software cases and all three untraced physical/home/clean-exit integrations
pass. Both native modes create arm=1/hand=1 and replay actual reuse. Component
mitigation is verified, not the exact cause or elimination of all prior task
hangs. Python calibration matching and formal stable gates remain OPEN.
