[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](budget_fault_recovery.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](budget_fault_recovery.zh-CN.md)

# Runtime Budget Refusal and Recovery

The preceding nominal allowance checkpoint
does not exercise exhaustion or measured recovery. This development protocol
adds real elapsed-time refusal and separately observes the original allowance
through physical failed-lift recovery. It does not change the 40 s limit.

## Pre-Command Fault

`pre_command_delay_41s_v1` is disabled by default and requires the controlled
shared computation budget. After successful initial admission, publish a durable
checkpoint, then defer first work for 41 real steady-clock seconds. Python's
existing 40 s watchdog refuses first; native sleeps 41 s then checks the original
allowance. No clock substitution, shortened budget, planning/controller call or
force injection is used in this fault. The task and normal physical capture stay
FAILED; a known native pre-command refusal can exit cleanly only with exhausted
budget, no open controller wait, empty dispatch history and no unknown stop.

An independent read-only ROS process subscribes to joints, simulator object pose,
checkpoint and task result. It issues no motion/service request. Preserve at
least 300 finite-grid samples, nominal 0.1 s cadence, maximum 0.5 s gap/receipt
age, at least 39 s before the received terminal and at least 1 s after it within
a 1.3-2.5 s terminal window. The original task ledger must independently prove
>=40 s consumed and no work/controller admissions. Checkpoint data is an exact
prefix of that ledger; same-host monotonic delivery lag must be 0-0.5 s.

Baseline is independently measured near home/open fingers and the table target.
Across samples require arm/finger drift <=1 mrad/0.1 mm, speeds <=0.02 rad/s and
0.002 m/s, object translation <=2 mm and rotation <=0.01 rad. Original joint
header/receipt and headerless world-Pose receipts remain unchanged. A pending
joint/pose pair waits for the real ROS clock instead of restamping future data.
This is receipt-based finite-grid, same-host evidence, not continuous
stationarity, synchronized sensing or an active-motion emergency stop.

## Measured Recovery

Use the existing `probe_down_8n_v1` in both backends: trigger at the measured
grasp probe, delay 0.15 s, duration 0.8 s, world force (0,0,-8) N on target_cube.
Do not change contact permissions, force/closure, planning budget or physical
thresholds. Qualify recovery continuity only when an actual failed probe enters
measured rollback/recovery and the single original budget timeline persists.
Native intermediate checkpoints must remain prefixes; actual controller calls
must still bind the complete history. If the disturbance does not trigger
recovery, retain it as noncoverage, not a recovery pass. A failed retry stays
failed even if its budget accounting is valid.

## Declared Matrix

After a clean source commit and software checks, run exactly four serial fresh
worlds without debugger: native pre-command refusal, Python refusal, native 8 N
recovery, Python 8 N recovery. All retain the same historical RGB-D snapshot,
initial admission, nominal geometry, shared hand/contact/final timing, v2 FK,
upright bias and strict cleanup. Recovery cases retain independent physics,
trace/rotation and home; refusal cases use the independent stopped-state audit
instead of a success-only home observer. Outer native/Python bounds stay
240/300 s; no replacement trials or pooled rates.

Preserve every task/physics failure and independent audit result separately.
Missing task/result, Stop acknowledgement or owned cleanup stops the matrix.
A terminal failed capture with confirmed cleanup stays failed and the next
declared case proceeds. Independent refusal SUCCESS never promotes task FAILED.
Actual exhausted recovery, active-motion cancellation, transaction/cancellation
scope matching, repeated cohorts, carrying rotation, planning quality and clean
reproduction remain separate before stable v1.1.0/M2 acceptance.

Software prerequisite after CLI repair: 3020 Python +317 C++ =3337 distinct passing cases.
Nineteen CTest wrappers and focused repeats are not extra cases. The first
floating-point endpoint fixture failure and its before-repair source are retained.

The initial source's matrix stops at native CLI preflight before any world starts:
the old scene guard incorrectly insists on the success-only home observer.
The repaired guard accepts the declared independent refusal audit only for its
explicit budget/profile combination; normal captures still require home feedback.
Keep that rejected attempt and its three unstarted cases separate. The repaired
source declares a new four-case matrix in a new directory, not a replacement.

The repaired matrix completes with both pre-command refusal audits SUCCESS while
their original task/physics/capture remain FAILED. Both 8 N runs complete the
physical task but neither enters recovery; their declared recovery captures stay
FAILED/noncoverage. The native collector waits until 240 s for a checkpoint that
cannot arrive after a terminal zero-recovery task. A subsequent collection-only
fix stops that impossible wait, preserves the same noncoverage verdict and passes
3026 Python +317 C++ =3343 software cases. No post-fix physical rerun or corrected
historical elapsed time is claimed. Measured recovery continuity remains open.

The frozen archive
retains all four FAILED captures, the two separate successful refusal audits and
the two successful physical tasks with zero recovery attempts. No mixed rate,
task promotion or recovery acceptance is inferred.
