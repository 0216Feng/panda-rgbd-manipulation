[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](mtc_execution.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](mtc_execution.zh-CN.md)

# MTC Simulation Execution

Development interface, not a stable-release acceptance result. The default
`mtc_plan_smoke.launch.py` remains planning-only. Execution is explicitly opt-in
and requires simulated time, measured `/joint_states`, detected object center,
and imported Gazebo collision geometry.

## Execution Route

MTC generates and densely audits the complete ten-motion task. A controller
adapter then sends its arm trajectories through MoveIt `/execute_trajectory`
and its hand trajectories through
`/panda_hand_controller/follow_joint_trajectory`. This is not `Task.execute()`
or the MTC `execute_task_solution` capability.

The MoveIt model retains a mimic finger, while Gazebo uses two physical effort
actuators. The adapter expands the hand command to both fingers, uniformly
retimes it to at least two seconds, and adds a 100 ms initial sampling lead.
It does not change the spatial path or bypass the bounded effort PID.
The arm sampling and interpolation planners use 0.15 velocity/acceleration
scaling; Cartesian planning uses 0.2. Each executed arm segment is independently
retimed with MoveIt TOTG at 0.15, a 1e-5 configuration-space path tolerance,
and 0.02 s resampling. The resampled trajectory must pass the dense collision,
bounds, endpoint-continuity, and Cartesian-line audit again before dispatch.
Nonzero endpoint velocity is rejected, not accepted by relaxing the controller.
Only finite TOTG endpoint roundoff within 1e-8 rad/s can be corrected to zero;
raw values, the fixed bound, and applied command derivatives are retained.
These settings are not yet a controlled Python/MTC comparison protocol.

Planning-scene updates carry collision permissions and attachment ownership,
but clear joint-state fields so that planned values cannot replace feedback.
An attached collision object is only MoveIt bookkeeping: this route never
teleports the Gazebo object or creates a physical attachment constraint.

## Safety And Evidence

- Verify arm, hand, and feedback controllers are `active`, not merely visible.
- Require fresh stationary joint feedback, with header and receipt ages at
  most 0.5 s. Arm/finger velocity limits are 0.02 rad/s and 0.002 m/s.
- Recheck fresh visual center before execution; reject movement over 5 mm.
- Require measured start and end agreement for every motion: 0.03 rad for
  arm joints and 0.004 m for each finger.
- Bound controller action waits; cancel only the owned goal on timeout.
  Cancellation acknowledgement and terminal confirmation are separate fields.
- Retain ordered joint commands, endpoint feedback, and scene-ownership events.
- Independently require Gazebo lift >= 0.05 m, placement error <= 0.05 m,
  final tilt <= 15 degrees, fresh pose feedback, and measured return home.
  Missing or nonfinite evidence fails closed.

The detector supplies a center for a known upright 50 x 50 x 80 mm box. Its
orientation field is a grasp convention, not measured object attitude; MTC
explicitly uses the known upright prior. Existing RGB-D offsets were calibrated
in simulation. Gazebo target pose is used by the independent evaluator, not
as the online MTC target-center input. This is not arbitrary-object 6D vision,
real-hardware validation, or industrial safety certification.

## Reproduce

From the repository in a sourced Ubuntu 24.04 / ROS 2 Jazzy environment:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation_cpp panda_manipulation
source install/setup.bash
python3 scripts/run_mtc_gazebo_smoke.py --output-dir artifacts/runs/mtc_execution/my_smoke
```

The output directory must not already exist. Each attempt freezes its world,
source fingerprints, effective model inputs, dependency versions, native
result, physical trace, validation, and cleanup signals. ROS discovery and
Gazebo transport are isolated from other runs. Cleanup targets only the owned
launch process group; this is not evidence of graceful whole-system shutdown.

Add `--require-clean-shutdown` to require both physical execution and clean
termination of every node started by this launch. The runner first signals
only the launch parent, which forwards the interrupt to its children. Bounded
group escalation is recorded and does not qualify as graceful shutdown.
`shutdown_health.json` retains the started/clean node sets and error markers;
`result.json` reports physical execution separately from shutdown health.
This local health check does not replace clean-environment release acceptance.

Physical development attempts and failures must remain in the evidence record.
The optional headless [native-service lifecycle path](native_service_lifecycle.md)
adds source-bound shutdown diagnosis and strict repetitions. It does not turn
GUI cleanup, the original CLI entry points or small physical smokes into stable
acceptance. Enable it explicitly with `--native-services --require-clean-shutdown`.
Passing a smoke does not satisfy the formal
[v1.1.0 acceptance gates](releases/v1.1.0-acceptance.md).
