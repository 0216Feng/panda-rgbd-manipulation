[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_payload_recovery.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](shared_payload_recovery.zh-CN.md)

# Measured Failed-Lift Recovery

## Development Scope

The refreshed recovery checkpoint
extends the [initial planned-open admission](planned_open_preclose.md) to the
measured rollback geometry and actual executed reapproach. Normal and actual
8 N/16 N probes pass separately. Native admission/recovery, calibration and
source/budget alignment remain unmatched; these single probes do not close repeat
or stable acceptance.

`shared_failed_lift_recovery_v1` is an optional Python simulation protocol, not
stable v1.1.0 acceptance or a matched Python/MTC comparison. Its default is
`none`; native MTC recovery is not implemented by this increment. The earlier
prerequisite archive
remains frozen and contains no automatic recovery run.

## Protocol

1. Execute a collision-checked probe and measure lift from two distinct fresh
   world Pose receipts. A lift below 15 mm, not missing/stale feedback, can
   request recovery. Tactile-only or preclose-drift retries are not declared.
2. Execute the strict shared 35 mm/finger recovery-open goal. No aborted action
   is promoted from its endpoint, and no hand goal is retried.
3. Observe ten post-open world poses over 0.2..1 s, fresh bilateral no-contact
   feedback, and all nine stationary joints. The steady-clock observation has
   a three-second deadline. Retain the original raw release evidence.
4. Admit only an upright settled object inside the unchanged reference/support
   envelope. Atomically remove attachment and restore the world box, preserving
   unrelated ACM entries. Require positive ACK, scene readback, and unchanged
   fresh evidence before/after Apply.
5. Project the measured world pose through the actual base transform. Translate
   pick waypoints, recompute the candidate attachment, preserve the placement
   objective, invalidate cached descent/joint targets, and retreat/reapproach
   with collision checking and at least 0.98 Cartesian fraction.
   Under shared hand/contact policies, every reapproach additionally requires
   `planned_open_recovery_v1`: fresh stopped/open nine-joint feedback and an
   unmasked private fraction 1.0 path bound to this rollback and refreshed pose.
   Execute that checked path; all replans repeat the admission.
6. Close at the shared 24 mm/finger target and remeasure the physical probe.
   At most two recovery attempts are declared. Successful recovery does not
   bypass placement, uprightness, home, perception, or clean-shutdown checks.

Raw motion status/error codes, checked fractions, step indexes, phase ownership,
probe receipts, controller results, admitted observations, transforms and scene
events are replayed from hash-bound source. Incomplete recovery remains FAILED.
Normal runs with zero recovery attempts are not recovery-success evidence.

## Development Captures

Build and commit the source before capture. Use new ignored output directories:

```bash
python3 scripts/run_shared_hand_python_smoke.py \
  --output-dir artifacts/runs/shared_recovery_normal_NEW \
  --gripper-execution-policy shared_hand_execution_v1 \
  --payload-contact-policy shared_payload_contacts_v1 \
  --payload-recovery-policy shared_failed_lift_recovery_v1 \
  --observe-home-feedback --require-clean-shutdown
```

For a separate physical fault capture, change the output directory and add
`--recovery-probe-disturbance`. The predeclared one-shot fault applies a real
Gazebo target wrench `[0, 0, -3]` N, delayed 0.15 simulation seconds after the
first executing probe, for 0.3 simulation seconds. It does not teleport the
object, skip a controller goal, or replace physics with attachment animation.
The capture passes its fault gate only if ARMED/APPLIED/CLEARED and an actual
failed probe followed by successful measured recovery are observed. A wrench
that fails to cause a failed lift is retained as a failed recovery diagnostic,
even if the ordinary manipulation task succeeds.

## Remaining Gates

The exact rollback representation follow-up
passes normal and actual 16 N recovery diagnostics with 2,372 distinct software
cases. Its 8 N capture stops on preclose drift before injection. Diagnose open-hand
candidate admissibility separately; all prior failures and gates stay frozen.

The authoritative source follow-up
verifies 510 source observations and one actual 16 N recovery. The 8 N capture
retains its exact rollback geometry audit failure despite physical recovery;
2,343 distinct software cases pass. These are diagnostics, not repeated acceptance.

The preceding source-separated diagnosis uses the
[authoritative prediction snapshot contract](prediction_source_snapshot.md).
It addresses missing source ownership before geometric search, not IK seeds or
physical acceptance thresholds; the declared three-case follow-up stays fixed.

The next development experiment follows the predeclared
[fault coverage protocol](protocols/shared_recovery_fault_coverage_v1.md): one
normal control and one capture for each fixed 8 N / 16 N profile. Injection,
measured failed lift, and completed recovery are graded separately; these
single diagnostic captures do not establish a recovery success rate.

The source-separated rollback repair
passes one actual 8 N failed-lift recovery and a normal control, with 2,314
distinct passing software cases. The 16 N capture fails candidate prevalidation
before injection; that fault remains unreached. The preceding two rollback
failures are retained in the coverage diagnosis.
These diagnostic captures do not close repeated or stable acceptance gates.

The source-bound integration archive
retains 2,293 passing distinct software cases and one normal physical regression.
A real 3 N probe disturbance does not cause a failed lift and remains a FAILED
recovery diagnostic. Both earlier runs have zero recovery attempts; neither
establishes actual actuated failed-lift recovery at that source.

Receipt freshness is not sensor acquisition time; headerless Gazebo Pose has no
invented timestamp. Reference-height checks are not independent support-contact
proof. The recovery scene scope checks do not lock the full scene or establish
continuous collision freedom. Normal and injected captures, repeated faults,
frame/calibration alignment, matched planning budgets and native recovery remain
separate requirements. Do not infer reliability or planner rankings from smokes.

See the [v1.1.0 acceptance plan](releases/v1.1.0-acceptance.md). No threshold is
relaxed, historic evidence is not regraded, and GitHub uploads need authorization.
