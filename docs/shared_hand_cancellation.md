[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_hand_cancellation.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](shared_hand_cancellation.zh-CN.md)

# Owned Hand Cancellation

The separate [native controller protocol](native_controller_cancellation.md)
documents the result-timeout observer and its remaining physical/fault gates.

## Development Protocol

This opt-in probe uses the existing `shared_hand_execution_v1` controller
waveform and collision audit, without changing contact permissions, tolerances,
or task success criteria. It requests cancellation after fresh feedback shows
both fingers have moved at least 0.0005 m from the first physical hand goal's
measured start. The motion-trigger wait is capped at two wall seconds and
sampled every 0.02 seconds. No subsequent arm or hand command
is allowed by that task. The task and physical trial must remain **FAILED**,
with the original injected failure reason preserved.

The owned cancellation observation requires a successful CancelGoal response
containing exactly that goal's UUID within five wall seconds, then a CANCELED
terminal result (status 5) within five further wall seconds. Pausing simulation
cannot extend these deadlines. Unconfirmed cancellation, including stopped
tasks awaiting acceptance, interlocks new tasks until operator restart.
Acknowledgement alone does not prove physical stationarity.

An independent, read-only JointState observer starts after the failed task
terminal. It collects a one-second window, bounded by two seconds, with fresh
receipt and simulation timestamps (maximum age 0.5 seconds). The final three
advancing samples must span at least 0.2 seconds; arm velocity is limited to
0.02 rad/s, finger velocity to 0.002 m/s, arm displacement to 0.001 rad, and
finger displacement to 0.0001 m. Both fingers must have moved at least 0.0001 m
from the measured command start, so an initially stationary robot cannot
substitute for an actual canceled motion. This observer never commands home,
stop, or any other motion.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation
source install/setup.bash
python3 scripts/run_shared_hand_cancel_smoke.py --output-dir artifacts/runs/shared_hand_cancel_20261004
```

Commit the source first and use a new output directory for every attempt. The
runner binds source/config/world hashes, retains the raw log and independently
recomputes controller and feedback gates. It requires complete native-backend
launch shutdown. A probe pass is **not a physical pick success**, formal fault
cohort, hardware emergency stop, continuous safety certificate, or Python/MTC
task equivalence. Native goal UUID acknowledgement alignment, late acceptance
and denial fault cohorts, full task/contact/snapshot parity, and stable v1.1.0
acceptance remain open. No experiment result is claimed before capture.

The first development attempt at source `5c7287b` failed the UUID verification:
Jazzy's generated UUID field is a NumPy uint8 array, not a list of built-in
integers. The controller acknowledged cancellation and returned CANCELED, but
the original overall failure remains unchanged. The follow-up normalizes
validated integral bytes to built-in integers; floats, booleans, out-of-range
bytes, different UUIDs, and timeout gates remain rejected.

The next attempt at `94c16bd` verified the UUID acknowledgement and canceled
terminal but failed the unchanged physical-motion gate: a fixed 0.2 wall-second
delay canceled before both fingers had moved 0.0001 m. It remains FAILED.
The measured-motion trigger replaces that timing assumption, not the physical
motion or stationarity limits. Missing motion or a goal completing before the
trigger still fails and cannot advance to arm motion.

The `b63e084` measured-trigger follow-up verifies the owned cancellation and
independent stationarity while retaining the expected task failure. Its
separate normal RGB-D pick regression also passes. Both earlier failed probes
and this separate positive pick are retained in the
[development archive](../artifacts/baselines/shared_hand_cancel_20261004/README.md).
This does not close formal fault or full-task comparison acceptance.
