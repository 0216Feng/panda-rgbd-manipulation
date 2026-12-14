[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_hand_execution.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](shared_hand_execution.zh-CN.md)

# Shared Physical Hand Execution

Predeclared development protocol, 2026-10-03. `shared_hand_execution_v1` is an
explicit opt-in execution policy; legacy and nominal shared-goal modes retain
their existing behavior. This is not a formal paired acceptance protocol.

| Input or gate | Common contract |
| --- | --- |
| Goals | Existing 35/24/35 mm per-finger open/close/release goals |
| Waveform | Both physical fingers; measured start at 0.1 s, symmetric target at 2.1 s |
| Derivatives/effort | Empty arrays on both points; existing bounded effort PID remains in control |
| Path position tolerance | Explicit 0.04 m per finger, unchanged from controller configuration |
| Goal position/velocity tolerances | Explicit 0.004 m / 0.02 m/s per finger, unchanged controller limits |
| Goal-time allowance | Explicit 4 s, matching the existing native budget rather than Python's inherited 2 s |
| Action wait | 5 s acceptance; 15 s result; failed/rejected/late results cannot become success |
| Snapshot | Nine finite positions/velocities, header and receipt ages at most 0.5 s |
| Feedback clock | ROS simulation clock; Python opt-in launch selects it, and startup rejects system-clock mode |
| Snapshot admission | Up to 10 s wall time to receive eligible feedback; rejected stale/future/moving samples never authorize motion |
| Stationary feedback | Arm speed at most 0.02 rad/s, finger speed at most 0.002 m/s |
| Collision audit | Actual measured arm/finger snapshot, independent finger interpolation at most 1 mm, 5 s wall budget |
| Endpoint | Successful action/code zero and measured fingers within 0.004 m, maximum 5 s wait |
| Hand-goal retries | Zero; no endpoint/contact promotion of aborted actions |

The audit uses existing MoveIt collision scenes without changing contact
permissions. Native execution checks bounds and collisions directly; Python
checks arm bounds and calls whole-robot `GetStateValidity` for every sample.
Both reject state drift exceeding 0.001 rad arm / 0.0001 m finger during the
audit before sending the goal. Sampled checks are not a continuous physics
collision proof. Collision permissions and task-level recovery remain partly
different and must still be aligned before a controlled full-task comparison.

On timeout, the Python path requests cancellation and ignores late success.
Task termination also cancels the owned pending hand goal. Service and action
callbacks are bound to their operation generation, so a stopped or superseded
operation cannot send another command, advance the task, or overwrite its failure.
This contract does not certify cancellation acknowledgement/terminal behavior
or the formal safe-stop cohort. Native cancellation evidence retains its
existing stricter handling. Physical lift and upright placement are measured
independently and cannot be replaced by successful hand action results.

After source commit and Release rebuild, capture separate fresh-world checks:

```bash
python3 scripts/run_shared_hand_python_smoke.py --diagnose-execution-descent \
  --observe-attachment-readback --observe-home-feedback --require-clean-shutdown \
  --gripper-execution-policy shared_hand_execution_v1 \
  --output-dir artifacts/runs/shared_hand_execution_python_admission_20261003

python3 scripts/run_mtc_gazebo_smoke.py \
  --native-services --require-clean-shutdown --observe-home-feedback \
  --grasp-candidate-policy shared_palm_v1 --gripper-command-policy shared_hand_goals_v1 \
  --gripper-execution-policy shared_hand_execution_v1 \
  --output-dir artifacts/runs/shared_hand_execution_native_admission_20261003
```

Keep actual commands, tolerances, measured starts/endpoints, collision audits,
action failures, independent physics and shutdown outcomes. Source-bound
readback must verify the sent waveform and controller results, not just the
policy label. Any extra task-level recovery commands make the three-command
comparison gate fail rather than disappear from the report. Prior budgets and
failures remain unchanged; captures are not pooled or ranked across frameworks.

Initial source `e13c267` produced two retained failures: Python rejected its
first stale/future/incomplete snapshot before any hand command; native completed
the physical task but the wrapper incorrectly expected result code 1 instead of
the installed `rclcpp_action::ResultCode::SUCCEEDED` value 4, and Gazebo required
forced shutdown. Neither capture is relabelled as passing. A subsequent source
revision corrects the status mapping and explicitly matches the native 10 s
snapshot admission window without accepting older or moving feedback. Follow-up
captures use separate `_admission` output directories, not the original paths.
That follow-up native check passes, including strict shutdown; Python still
rejects 500 samples over 10 s. Inspection identifies a clock-domain mismatch:
the Python Gazebo pipeline previously used system time for simulation-stamped
joints. The next opt-in launch repair selects simulation time and rejects a
misconfigured startup. Its separate check uses a `_simclock` directory; legacy
launch behavior and all feedback/physical limits remain unchanged.

This protocol is a development check, not stable passing evidence. The
[v1.1.0 formal gates](releases/v1.1.0-acceptance.md) stay open.

The `_simclock` Python follow-up now passes three strict hand commands,
independent physics, 67 attachment reads, post-terminal home and complete clean
shutdown. Both positive checks and all three earlier failures are retained in
the [five-attempt archive](../artifacts/baselines/shared_hand_execution_20261003/README.md).
Recorded commands refer to immutable captures; choose a new output directory
for reproduction. No full-task matching or reliability conclusion follows.

The next [owned-goal cancellation protocol](shared_hand_cancellation.md)
adds bounded UUID acknowledgement and canceled-terminal observation, plus an
independent post-cancel feedback probe. Its task failures are not counted as
successful picks or included in the frozen five-attempt archive.
