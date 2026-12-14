[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_arm_timing.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](shared_arm_timing.zh-CN.md)

# Shared Final Arm Timing

Opt-in `shared_arm_timing_v1`; default `none` preserves legacy behavior. Native
execution and the Python final-command retiming service use the same C++ function
and MoveIt TOTG parameters: path tolerance 1e-5, resample dt 0.02 s, min angle 1e-6.

| Verified contact phase | Velocity/acceleration scaling |
| --- | --- |
| READY_WORLD / FINISHED_WORLD | 0.10 / 0.10 |
| APPROACH_WORLD / RELEASED_CLEARANCE | 0.05 / 0.05 |
| ATTACHED_LIFT / ATTACHED_TRANSFER | 0.03 / 0.03 |
| ATTACHED_DESCENT | 0.01 / 0.01 |

Hand waveform/goals, geometry, candidate inventory, planning/retry/recovery and
controller wall budgets are unchanged. Payload calibration is deliberately not
changed in this iteration. Planning adapter timing/path behavior still differs;
this aligns final execution time-law parameters, not every planning variable.

Python cannot rely on only private prediction: cached pre-grasp and other paths
can originate in MoveGroup. Shared mode therefore makes MoveGroup planning-only
and routes every final arm command through `/retime_arm_trajectory`, implemented
by the existing read-only prediction server. It acquires the authoritative scene,
checks the current contact phase and retimed collision/bounds paths, and never
executes, writes scenes or substitutes target truth for perception. Its source
read remains bounded at 2 s; total work at 6 s/4096 validation samples. Client
timeout is 7 s with pending-request removal. Existing source/failure conditions
are not relaxed; incomplete provenance prevents command dispatch.

Controller start-state checks run after retiming. Returned trajectory SHA-256 is
bound to the actual dispatched trajectory, phase and stage, then to actual action
status/error. Native records shared timing immediately before the arm command and
re-audits its actual geometry under existing Cartesian/collision checks. Hand
commands remain on the separate shared hand policy.

The installed TOTG can emit a small nonzero initial velocity. Preserve that raw
value and check scaled model velocity bounds; do not pretend it is zero. The
measured start still passes existing stationarity checks. Raw terminal velocity
must be within 1e-8 rad/s before exact terminal-zero normalization, as in the
previous native policy. Geometric endpoints must remain within 1e-9. No controller
failure or missing source proof becomes successful solely because timing changed.

## Predeclared Activation Controls

After full regression and a clean source commit, execute exactly three serial
fresh worlds under `artifacts/runs/shared_arm_timing_20261009/captures/`:

1. Native upright cost bias, legacy timing `none`.
2. Native upright cost bias, `shared_arm_timing_v1`.
3. Python upright cost bias, `shared_arm_timing_v1`.

Use the same guarded shared admission/nominal geometry/hand/contact policies,
measured recovery, physical pose trace and receipt-aligned rotation telemetry.
No injected disturbance; reuse historical snapshot
`afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519` without reacquisition
or restamping. Keep 240/300 s native/Python total bounds and old controller/planning
deadlines. Terminal failures remain and the next control runs; missing terminal
or unconfirmed owned cleanup stops the matrix without restarting attempts.

Require complete physical/upright/home/clean-exit and original telemetry/timing
replay. These are activation controls, not a repeated causal/reliability ablation;
report slowing/collision/budget rejection too. A passing activation precedes a new
frozen repeated study, not stable promotion. Source RPC identity, calibration,
planning budgets/adapters and formal v1.1.0/M2 gates remain separately OPEN.

Software prerequisite: 2781 Python + 278 C++ = 3059 distinct passing cases.
Preserve initial const-accessor build failure and missing-acceleration-limit
fixture failure; production does not invent acceleration limits. Focused tests
and 15 CTest wrappers are not extra cases.

## Activation Outcome

The mixed first matrix
retains native legacy lifecycle-read failure, native shared success, and Python
shared complete failure on Gazebo shutdown. Both shared actual command time laws
replay, but complete activation and stability improvement are not established.
Preserve these outcomes before new-source lifecycle/shutdown repairs.
