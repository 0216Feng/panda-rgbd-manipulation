[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](attachment_pose_calibration.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](attachment_pose_calibration.zh-CN.md)

# Attachment Pose Calibration

Development evidence:
source b105d2f passes a separate pilot and a declared three-scene Python group,
with independent replay and clean exits. Observed calibration rotations are
0.559-1.387 degrees; the original 23.234 degree failure measurement is verified
offline only. The OMPL fallback has software coverage but was not triggered in
these successful captures. A separate native development capture
on source fd769c5 passes physical placement, home and clean exit with a 1.272 degree
calibration and 1.600 mm placement error. New paired qualification, larger-angle
physical coverage and complete cohorts remain open; these groups are not pooled.

`python_owned_attachment_pose_calibration_v2` is an opt-in Python development
mode for a held object that rotates during grasping. The default `auto` request
continues to select the existing translation calibration.

The initial target center and upright orientation prior still come from the
frozen RGB-D input. After the existing successful lift probe, the new mode uses
the recorded Gazebo object rotation change and the shared measured FK response
to update the hand-to-object pose. Its source is explicitly recorded as
`simulator_pose_delta_plus_initial_orientation_prior`, with `visual_6d_pose=false`.
It does not estimate an unknown initial visual orientation.

The object rotation change is expressed in the robot base frame before it is
applied to the initial prior. The placement target then uses the full transform:

```text
base_T_hand_goal = base_T_object_goal * inverse(hand_T_object)
```

Both the initial placement endpoint check and the post-calibration placement use
the shared upright object goal. The pre-place waypoint is rebuilt from the
resulting hand goal. Candidate symmetry rotations continue to preserve the
placed object's center.

During real execution, an incomplete but valid Cartesian transfer response can
use the existing one-shot measured-state OMPL fallback after its original
Cartesian retry. Tactile and rigid-payload checks still gate that transition;
the partial Cartesian trajectory is not executed. Invalid responses and virtual
execution retain their failure path. The shared computation budget is reused.

Admission retains the 20 mm translation bound and adds a 30 degree rotation
bound. A calibration transaction rejects more than one degree of subsequent
object rotation. Existing fresh/stationary feedback, 150 ms observation,
read/apply/read acknowledgement, ownership/contact checks and 6.15 s transaction
budget still apply. This mode requires controlled shared nominal execution and
the two-link measured FK sampling policy.

Add the following option to the existing source-bound Python collector command:

```text
--owned-attachment-calibration-policy python_owned_attachment_pose_calibration_v2
```

The corresponding launch argument is
`owned_attachment_calibration_policy:=python_owned_attachment_pose_calibration_v2`.
The collector records the explicit request and verifies the effective policy.
This experimental option has separate provenance from the existing frozen
regression protocol; a successful development capture does not award a formal
cohort gate. Fresh paired physical qualification remains required.

## Native Development Mode

The opt-in native counterpart is
`--native-payload-calibration-policy native_measured_attachment_pose_suffix_v2`.
It uses the same base-frame rotation increment, initial orientation prior and
20 mm / 30 degree admission limits. Default `none` and native translation-only
v1 behavior are unchanged. The MTC replacement suffix plans the upright object
goal using the updated full attachment transform; it is then audited and sent
through the existing controller adapter, not `Task.execute()`.

After suffix planning and again after acknowledged model application/readback,
the native mode records raw object poses and held nine-joint feedback. Both
checkpoints require fresh observations within 150 ms, object drift no more than
2 mm / 1 degree, and unchanged joint positions within 1 mrad for the arm and
0.1 mm for the fingers. Independent Python replay reconstructs the attachment,
checks both checkpoints in order and rejects suffix commands issued before the
second check. Existing contact, collision, task budget and physical verdicts
remain separate requirements. These are implementation checks, not evidence of
native physical reliability; wider native physical coverage and paired cohorts remain open.

See [translation calibration](python_attachment_calibration.md),
[source-bound regression](random_regression_runner.md), and
[stable acceptance](releases/v1.1.0-acceptance.md).
