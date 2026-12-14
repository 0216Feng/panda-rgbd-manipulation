[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](measured_fk_sampling.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](measured_fk_sampling.zh-CN.md)

# Shared Measured FK Sampling

Controlled Python owned-attachment calibration and native measured suffix
calibration now use `shared_measured_fk_sampling_v2`. Outside guarded controlled
Python execution, the old stationary TF path is unchanged. This is a sampling
increment, not complete framework-policy matching or stable acceptance.

## Contract

Freeze one original measured JointState and its original receipt time. Canonical
input is seven Panda arm joints followed by both finger joints, with finite
positions and velocities. Require arm/finger speeds <=0.02 rad/s and 0.002 m/s,
held finger positions 0.024 +/-0.004 m and original header/receipt ages <=150 ms.
Keep real ROS-clock alignment; never restamp, substitute a planned state or
replace a late response with newer joints.

Both clients call the existing MoveIt `/compute_fk` service for `panda_hand` and
`panda_link0` together, in the admitted model root `world`. Send all nine frozen
positions/velocities and original header stamp in a non-diff RobotState. Require
two finite unit poses in exact link order and the same root frame, then compute
base-inverse times hand to express the result in `panda_link0`. The robot model is
bound by existing shared initial admission; this protocol does not add a new
RMW provider-identity or network-authentication guarantee.

The original 150 ms observation bound now includes clock alignment and the FK
round trip. Recheck original joint header/receipt and frozen simulator pose
receipt freshness at response completion. Python uses a steady-clock timer and
removes a timed-out read-only request; native waits only for the remaining
observation time and removes its pending request on timeout. C++ retains the FK
client as a node member and independently computes local RobotState FK from the
same nine positions for both links, rejecting matrix discrepancy >1e-9.

The Gazebo URDF mounts the base at world Z=0.72 m. Initial v1 incorrectly required
native model root `panda_link0`; Python passed but native rejected before its FK
request and exited 1. That matrix stays SUCCESS/FAILED. v2 projects hand and
nominal object correctly and rotates simulator reference/sample deltas into the
base frame rather than deleting the failed admission check.

[MoveIt 2.12.4's FK capability](https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/move_group/src/default_capabilities/kinematics_service_capability.cpp)
transforms output when the requested frame differs from the model frame. Using
the declared model root avoids that branch; both base and hand come from one
frozen FK state, not an independently updated hand TF.

Evidence retains request fields, original joint stamp, response fields and raw
response stamps/paired root poses, client ROS/wall clocks and observation time. The FK response
stamp is recorded as returned, not claimed to be the sensor acquisition stamp.
Returned pose must equal the hand pose used in calibration. Historical native
`hand_world`/`nominal_object_world` field names remain, but new records truthfully
tag their coordinates `panda_link0`, not simulator world.

Simulator translation delta plus nominal object orientation prior remains the
calibration source, preserving visual-center bias and the 20 mm correction bound.
This does not create visual 6D, force feedback, synchronized RGB-D acquisition,
continuous stationarity or a distributed scene lock.

Python still performs proposal/pre-apply/post-readback observations in the
existing 6.15 s owner transaction. Native still acquires an authoritative scene,
plans an audited suffix from its remaining planning budget and rechecks state
before applying it. These different observation/transaction/planning scopes are
not declared matched by sharing the initial FK measurement contract.

## Frozen Replay

Replay binds frozen request joints, raw clocks, response pose and the hand used
by calibration. New Python-format replay requires the manifest-bound sampling
module; a missing dependency fails instead of importing current code. Old TF,
v1 single-link and old native-format records keep their original checks. Replay is not a second
independent numerical FK implementation. C++'s local FK cross-check is runtime
evidence from the bound model and source, not an offline physics oracle.

## Declared Integration Matrix

After software checks and a clean source commit, run exactly two serial fresh
worlds without debugger: native measured calibrated suffix, then controlled
Python calibrated owner. This new v2 repair cohort does not replace the completed
v1 matrix. Use the same frozen RGB-D snapshot and retain shared initial
admission/nominal geometry/hand/contact/final timing, upright bias, measured
recovery, independent physics/trace/rotation/home and strict clean exit. No
force/source injection. Python/native total bounds stay 300/240 s.

Retain all results, including initial software failures. No replacement runs.
Missing task terminal/result, Stop acknowledgement or confirmed owned cleanup
stops the matrix. A terminal failed capture with confirmed cleanup stays failed
and the next declared case proceeds. Require actual shared FK proof in all
Python calibration observations and native local-FK cross-check, plus adopted
owner/suffix, approved/sent timing and independent complete-task checks.

No framework ranking or reliability claim follows from two integration samples.
Sampling admission failures, shutdown, carrying rotation, search/recovery budgets,
matched repeated physics/safety, custom OMPL quality/ablation, clean reproduction
and formal v1.1.0/M2 acceptance remain separately accountable.

## Observed Outcome

The frozen archive
retains initial v1 SUCCESS/FAILED and separate v2 SUCCESS/SUCCESS. Native paired
FK takes 4.540 ms with local matrix error 2.771216217459265e-16; Python's three
observations take 2.957/2.501/2.632 ms. Complete physics/home/exit passes, but
Python repair placement error is 15.721 mm and residual carrying rotations remain.
3281 latest software cases pass. Initial test failures and the native model-root
failure are retained; no cross-source pooled rate, accuracy improvement or formal
policy/reliability acceptance is inferred. Align transaction/search/recovery
budgets before matched repeated cohorts.
