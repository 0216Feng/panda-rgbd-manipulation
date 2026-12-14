[English](loaded_transfer_y_bound.md) | [简体中文](loaded_transfer_y_bound.zh-CN.md)

# Tighter base-Y carry diagnostic

Two simulated yaw-zero transfers crossed the 1 degree attachment-rotation
limit primarily around the hand Y (finger-closing) axis. At the respective
first violating samples, the hand's base-Y rotation-vector residual relative
to its pre-place target was 2.820 and 2.564 degrees. A discrete rigid-box replay
found no overlap with the static SDF world in 1,296 recorded payload poses.
It cannot exclude transient contact, arm/hand collision, or establish the
grasp-slip mechanism.

`--loaded-transfer-tilt-profile base_y_0p03_v1` tightens only the base-Y
tolerance from 0.05 to 0.03 rad. It requires the existing watched, constrained,
fixed yaw-zero Python route. The nominal profile, X/yaw tolerances, targets,
hand commands, original collision checks and attachment thresholds are
unchanged. Both private planning and final retiming must use the new bound.

On the same archived trajectory, reconstructed scene and installed service,
the nominal constraint returned 1,811 waypoints after 1,813 checks. With only
Y tightened, state 654 was rejected and no trajectory was returned. This
read-only counterexample shows the bound changes admissibility; it does not
show a new feasible route, physical success, or release acceptance.

## Z-axis follow-up

In a later tight-Y simulation, the owned transfer was canceled at 1.257
degrees of measured payload drift. At that sample, the hand's rotation
vector relative to the pre-place target had Y and Z components of 0.897 and
-14.858 degrees. This association does not identify the slip mechanism.

`--loaded-transfer-tilt-profile base_y_0p03_yaw_0p10_v1` changes only the
base-Z rotation-vector tolerance from pi to 0.10 rad compared with
`base_y_0p03_v1`. The same watched fixed yaw-zero route is required; the
rotation-vector component is not an Euler yaw angle. The payload watchdog,
grip settings and other planning and execution limits are unchanged.
