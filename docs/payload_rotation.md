[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](payload_rotation.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](payload_rotation.zh-CN.md)

# Object-to-Hand Rotation Diagnostics

Opt-in runner switch: `--observe-transfer-rotation`. This extends the existing
transfer recorder; its legacy CSV schema remains unchanged when disabled.
No controller command, motion parameter, scene mutation or perception input is
added. Gazebo target pose/contact truth is used only for simulation diagnostics.

The recorder keeps bounded pose/contact histories. It selects a new target pose
whose ROS receipt time is covered by fresh measured TF and requests `world` to
`panda_hand` **at that receipt time**, not `Time()`/latest as a substitute. Returned
TF time must equal the requested time. Pose ROS/steady receipt age and preceding
contact ROS/steady receipt age must be within 0.25 s. Missing, future, stale or
malformed data remains missing/rejected, not replaced by nominal values.
The target `Pose` has no header: receipt-time pairing is not acquisition-time
synchronization and cannot prove exact contact/collision causality.

Relative quaternion is `inverse(world_hand) * world_object`. The angular change
uses absolute quaternion dot products so opposite quaternion signs are equivalent.
The baseline is the first real bilateral-contact observation at least 0.02 m above
the first valid target height. It does not rely on task labels or a nominal grasp.
World tilt, hand/world rotation, object/world rotation and object/hand rotation are
recorded separately. Summaries report bilateral/contact-supported elevated windows;
post-release motion is not silently counted as held-object rotation.

At least 20 bilateral elevated samples and a real baseline are required for the
requested diagnostic audit. CSV receipts, exact TF query/return times, measured
quaternions, contact/elevation flags, denominators and maxima are replayed; floating
angle reprojection allows 1e-5 degree numerical tolerance only. No physical safety
threshold changes. Capacity/invalid-input loss fails the audit. Pre-clock startup
receipts are disclosed and not restamped. CSV/summary files are new-file-only in
this mode. Native stage coverage is incomplete and may retain a cached probe label;
the geometric/contact baseline is shared instead of inventing native task phases.

## Predeclared Development Capture

After full regression and a clean source commit, run one Python and one native
fresh-world control at `artifacts/runs/payload_rotation_20261009/captures/` with
shared admission/geometry/hand/contact policies, measured recovery,
`--observe-physical-trace --observe-transfer-rotation` and no injected disturbance.
Keep 300/240 s bounds and all existing physical/upright/home/clean-exit criteria.
Reuse historical snapshot
`afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519`.
Do not reacquire, restamp, replace or restart attempts. Run both once after terminal
outcomes; missing task terminal evidence stops the matrix. Diagnostic failure is
a failed complete capture even if task/physics pass; retain each verdict separately.

Software prerequisite: 2713 Python + 272 C++ = 2985 distinct passing cases.
122 focused cases and 15 CTest wrappers are not extra. Default motion behavior
and old telemetry schema are preserved; recorder shutdown now handles shutdown
events while always cleaning the node/context. Do not infer slip versus compliance
from relative rotation alone or claim framework ranking/reliability from these
single controls. Calibration/timing/budgets and formal v1.1.0/M2 gates remain OPEN.

Both integrated controls
now pass original CSV replay and complete physics/home/clean exit. They show
object-to-hand rotation, not just commanded hand rotation. Candidate preference
needs a within-backend controlled ablation before any causal improvement claim.
