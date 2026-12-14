[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_controller_cancellation.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](native_controller_cancellation.zh-CN.md)

# Native Controller Cancellation

The [native/Python arm-stop development matrix](../artifacts/baselines/native_arm_motion_cancel_20261015/README.md)
adds raw native arm cancellation and independent finite stationarity with an explicit
owned execution capability. Initial source-contract grading failure is retained.
This closes one development probe only, not formal fault/reliability or full parity.

## Contract

The native MTC controller adapter retains an accepted goal's original result-timeout failure, requests cancellation exactly once, and observes both futures on its task thread. Executor callbacks must remain non-blocking. This is controller-protocol evidence, not a physical-stop certificate or stable acceptance.

Observation uses `steady_clock`, not simulation time. The acknowledgement budget is five seconds; the terminal budget is five further seconds, anchored to the acknowledgement or its original five-second deadline. A terminal may arrive first. A delayed acknowledgement cannot restart the total budget.

- CancelGoal must return code 0 and exactly one `goals_canceling` entry matching the accepted goal's 16-byte UUID.
- The terminal must be CANCELED (status 5), with the wrapped result bound to that same UUID.
- Response and terminal payload must be non-null. Observed times must be finite, nonnegative and within budget, with no transport/deadline exceptions.
- The task remains FAILED with its original timeout reason. No subsequent task motion or retry is permitted. Unconfirmed cleanup interlocks new goals.

`controller_cancellations` retains UUIDs, return code, terminal status/error code, elapsed times, errors, action name, stage and original reason. `physical_stop_verified` is always false. Hand records share `shared_hand_cancel_v1`; arm records use `owned_controller_cancel_v1`. Normal action-success and physical task criteria remain unchanged.

## Verification Protocol

Pure tests reject wrong/empty/multiple UUIDs, denied acknowledgements, non-canceled terminals, missing/nonfinite/late times, null payloads and transport exceptions. Real ROS action transport tests exercise an owned goal alongside another active goal, cancellation rejection, acknowledgement followed by ABORTED, and acknowledgement without a terminal. They use a local test action server, not Gazebo or hardware.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation_cpp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon test --packages-select panda_manipulation_cpp --event-handlers console_direct+
colcon test-result --verbose
```

After the Release build, capture a separate clean-source, fresh-world native physical regression. Retain logs, build fingerprints, independent physics and shutdown results. Do not relabel earlier attempts. No result is claimed before verification.

## Opt-In Measured-Motion Probe

The development probe is disabled by default. It uses the unchanged shared initial
hand command, fresh stationary measured start and whole-robot collision sweep. It
cancels only after both measured fingers have moved at least 0.5 mm within two wall
seconds. Failure to observe motion does not fall back to a wall-delay trigger.
The native task and independent physical validator must both remain FAILED.

A separate read-only ROS collector observes one post-terminal second (maximum two),
using advancing fresh joint stamps. At least three samples spanning 0.2 s must
satisfy the existing arm/finger speed limits of 0.02 rad/s and 0.002 m/s, and
displacement limits of 0.001 rad and 0.0001 m. It binds raw feedback to the original
goal UUID and measured command start; it cannot send motion or certify home.
No retry, attachment, arm motion or success promotion is permitted.
Only this expected probe reason with verified owned cancellation can end the native
process cleanly (exit 0). Its published task state and physical validator remain
FAILED. An unverified trigger/cancel or unrelated failure still exits nonzero.

```bash
python3 scripts/run_mtc_gazebo_smoke.py --native-services --require-clean-shutdown \
  --grasp-candidate-policy shared_palm_v1 --gripper-command-policy shared_hand_goals_v1 \
  --gripper-execution-policy shared_hand_execution_v1 --probe-hand-cancellation \
  --output-dir artifacts/runs/native_hand_cancel_motion
```

Commit source and build both packages in Release before capturing. Archive original
logs, stop samples, model/build/source bindings and clean process exits. Frozen
replay uses the native raw schema, not invented Python task commands. Keep a normal
physical regression separate. Probe success is not a successful pick or a fault cohort.
The runner copies the build executable, removes its RPATH through a source-bound
CMake script, and requires the complete normalized SHA256 to equal the installed
ROS executable. Original build and installed digests are retained. No code/data
sections are excluded. A direct `cmake --build` is insufficient when installation copies targets.

## Remaining Gates

The development checkpoint
retains the fixture and path failures, passing software follow-up, and a separate
normal native physical regression. It is not a new release candidate.

The separate measured-motion checkpoint
verifies one native hand cancel with independent stop feedback, retains the original
shutdown failure and includes a separate normal physical regression. This does not
complete a formal fault cohort or stable release.

Late acceptance currently requests best-effort cancellation at most once, but does not prove acknowledgement, terminal status or physical stop. Acceptance timeout always sets `controller_stop_unconfirmed=true` and fails the task. Full late-acceptance/denial and arm-cancellation fault cohorts, matched contact ownership and sensor/scene snapshots, and [stable acceptance](releases/v1.1.0-acceptance.md) remain open. Software transport results must not be counted as physical trials or full Python/MTC parity.
