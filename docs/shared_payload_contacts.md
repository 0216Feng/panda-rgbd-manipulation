[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_payload_contacts.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](shared_payload_contacts.zh-CN.md)

# Shared Payload Contact Policy

Development prerequisite for v1.1.0, not stable acceptance or a controlled
Python/MTC comparison. The opt-in `shared_payload_contacts_v1` keeps the known
50 x 50 x 80 mm target box present throughout normal pick-and-place.
Legacy behavior is unchanged unless this policy is selected.

| Phase | Target owner | Finger/target allowed | Table/target allowed |
| --- | --- | --- | --- |
| READY_WORLD | World | No | No |
| APPROACH_WORLD | World | Yes | No |
| ATTACHED_LIFT | panda_hand | Yes | Yes |
| ATTACHED_TRANSFER | panda_hand | Yes | No |
| ATTACHED_DESCENT | panda_hand | Yes | Yes |
| RELEASED_CLEARANCE | World | Yes | Yes |
| FINISHED_WORLD | World | No | No |

Only `panda_leftfinger`, `panda_rightfinger` and `table` are managed contact
pairs. Positive target defaults, palm/obstacle permissions, duplicate ownership,
foreign attachments, malformed geometry and nonempty implicit touch-link sets
fail closed. Unrelated ACM permissions and defaults are preserved. World and
attached ownership switch in one scene diff, not two unacknowledged publications.

Python disables the legacy target-object publisher in this mode. It reads the
current scene, merges only managed pairs, applies the diff, requires a positive
ACK and reads back the resulting box/owner/ACM before continuation. Each service
has a two-second wall deadline; the three-call transaction has a 6.15-second
grading bound and a maximum of 64 phase events. Raw expected/observed snapshots
are retained. The previous phase must still match before the next update.

MTC moves finger-contact allowance before approach/IK and clears finger/support
permissions only after retreat. It audits every planned segment's start/end
phase and uses the existing two-second [scene readback guard](execution_scene_readback.md)
after updates and immediately before all ten controller commands. Replay
checks actual raw snapshots and stage order rather than trusting a `match` label.

Its opt-in generator wrapper also applies the same contact flags to generated
grasp/place scenes before IK. MTC generators copy the monitored stage's scene;
moving an adjacent modification stage alone does not update that copied scene.
This adaptation preserves target geometry, ownership and unrelated permissions.
See the upstream [generator implementation](https://github.com/moveit/moveit_task_constructor/blob/ros2/core/src/stages/generate_pose.cpp).

## Development Capture

Build/install and commit source before running. Use new ignored output directories.

```bash
python3 scripts/run_mtc_gazebo_smoke.py \
  --output-dir artifacts/runs/native_shared_contacts \
  --native-services --require-clean-shutdown --observe-home-feedback \
  --grasp-candidate-policy shared_palm_v1 \
  --gripper-command-policy shared_hand_goals_v1 \
  --gripper-execution-policy shared_hand_execution_v1 \
  --verify-execution-scene --payload-contact-policy shared_payload_contacts_v1

python3 scripts/run_shared_hand_python_smoke.py \
  --output-dir artifacts/runs/python_shared_contacts \
  --require-clean-shutdown --observe-home-feedback \
  --gripper-execution-policy shared_hand_execution_v1 \
  --payload-contact-policy shared_payload_contacts_v1
```

The normal physical lift, placement, upright pose, independent home-feedback
and clean-shutdown gates remain mandatory. No collision/fraction threshold is
relaxed. Separate smokes are not pooled or used to rank frameworks.

## Remaining Boundaries

### Measured Failed-Lift Recovery Prerequisite

Development work, 2026-10-05: the Python shared-mode callback now retains a
bounded 32-sample buffer of complete world poses, monotonically increasing
receipt identities and raw bilateral contact names. The Gazebo Pose bridge is
headerless: receipt freshness does not establish sensor acquisition time or
real-hardware synchronization. Legacy callbacks remain unchanged.

An explicit rollback transaction is implemented separately from nominal phase
ordering. It requires strict terminal recovery-open success at 0.035 m, fresh
stopped nine-joint feedback, fresh bilateral no-contact evidence, and ten
distinct post-open poses over 0.2..1 s. Maximum receipt age is 150 ms, maximum
sample gap is 100 ms, settling spread is 1 mm/1 degree, initial-reference
translation is at most 100 mm, reference center-height error at most 5 mm,
and reference rotation/upright tilt at most 5 degrees. The complete observation
must finish within three wall seconds. The height check uses the initial
measured reference, not an independent support contact or tabletop estimate.

Only this measured entry point can change ATTACHED_LIFT to APPROACH_WORLD.
The single diff removes attachment and adds the unchanged known box at its
measured world pose, merges only managed contact pairs, requires ACK/readback,
and refreshes release evidence before Apply and after readback. A change during
the transaction prevents continuation. Frozen replay binds the recovery helper
and checks raw pre/post release evidence and measured geometry.

**Automatic failed-lift retry remains disabled by default.** The optional
[measured recovery protocol](shared_payload_recovery.md) now integrates strict
recovery goals, observation lifecycle, rollback and measured retreat/reapproach.
Actual physical fault captures remain required; implementation/software checks
alone cannot prove recovery or close the controlled-comparison gate.

The source-bound prerequisite archive
retains 2,238 distinct passing software cases and a separate normal physical
regression with complete pose telemetry. No physical failed-lift recovery was
executed or accepted by that archive.

- These are discrete phase admissions, not a scene lock or continuous-path proof.
- The source-separated three-attempt archive
  retains two failures and a repaired native physical pass with all seven phases
  and 27 readbacks. Those original Python failures remain unchanged. The later
  private-prediction archive
  retains three additional failed development probes, including actual approach,
  closure and bilateral contact before the attachment ACK failure. Its final
  atomic attachment repair passes software regression. A separate
  2026-10-05 Python physical regression
  now passes lift, placement, home and 22/22 clean exits. It does not establish
  matched backend protocols or close the formal comparison gate.
- A failed physical lift cannot re-enter approach with a stale attached owner.
  Default shared mode explicitly fails. Optional recovery requires its own
  verified measured-pose admission; legacy recovery remains unchanged.
- Known-box attachment and release geometry use candidate/placement estimates,
  not a claim of measured contact geometry. Python physical calibration and
  recovery, arm timing, task starts, planning budgets and snapshots still need
  alignment before the formal comparison.
- The old attachment observer expects broader legacy touch links and is not
  used to certify this new policy. New raw phase replay is a separate check.
- Shared-mode nominal loaded-path lookahead now uses the read-only
  `/evaluate_payload_prediction` service. It clones and decouples a monitored
  full scene, changes only private target ownership and three contact pairs, and
  checks IK, Cartesian paths or OMPL plans against that private scene. Endpoint,
  lift, transfer, descent, released clearance and home predictions no longer
  overlay an attached RobotState on a duplicated world target. The legacy mode
  is unchanged. One new source-bound physical regression passes; the earlier
  archived Python attempts remain FAILED, and formal cohort evidence is open.
- Prediction work is limited to sixteen Cartesian waypoints, 1..20 mm steps,
  4,096 validity samples and a cooperative six-second steady-clock budget.
  OMPL receives one attempt and at most five seconds. This is not hard process
  preemption, a scene lock, continuous collision proof or physical grasp proof.
  Returned source/predicted scopes are checked against the phase owner's
  snapshot; mismatches fail rather than changing the execution scene.
- Prediction uses MoveIt's existing IK, CartesianInterpolator, OMPL pipeline
  and TOTG with 0.001 rad positive path tolerance (zero is invalid in Jazzy), followed by bounded interpolated collision
  checks. It sends no controller commands and publishes no PlanningScene diff.
  The shared-mode service starts only when explicitly selected; its private
  source evidence and rejected requests are included in task results.

Interface references: [ApplyPlanningScene](https://github.com/moveit/moveit_msgs/blob/ros2/srv/ApplyPlanningScene.srv),
[AttachedCollisionObject](https://github.com/moveit/moveit_msgs/blob/ros2/msg/AttachedCollisionObject.msg)
and [MoveIt 2.12.4 FCL contact handling](https://github.com/moveit/moveit2/blob/2.12.4/moveit_core/collision_detection_fcl/src/collision_common.cpp).
Boolean scene snapshots cannot represent conditional contact callbacks.
