[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](full_probe_recovery.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](full_probe_recovery.zh-CN.md)

# Full-Probe Load and Budget Continuity

The preceding 8 N pilot
uses a 0.8 s pulse; both measured probe lifts remain above 15 mm and recovery is
not exercised. This new independent configuration preserves that evidence and
all original profiles.

## New Declared Input

`probe_down_8n_full_probe_v1` retains world force (0,0,-8) N, target_cube, measured
probe trigger and 0.15 s delay. Only duration changes to 3.0 simulation seconds.
No collision rule, gripper closure, 15 mm lift threshold, Cartesian fraction,
20 mm calibration envelope, controller timeout or 40 s computation allowance
changes. This is a simulated external-load stress case, not a nominal benchmark.

Do not assume duration implies coverage. Require actual ARMED/APPLIED/CLEARED
command events with original simulation and monotonic clocks, full declared
duration, applied before probe evaluation and cleared at/after evaluation but no
later than actual verified recovery-open completion. Recovery motion/admission
retains its existing independent released-object/stopped-state requirements.
Old short profiles keep their original rule: clear by probe evaluation. New
checks are profile-specific, not retrospective relaxation. Sent command windows
are not measured-wrench realization or a causal failure oracle.

## Continuity Audit

Require an actual measured failed probe, verified rollback/retry and complete
successful recovery before qualifying this gate. The final computation ledger
must retain exactly one original start and bind the actual controller history.
Native original-attempt and retreat snapshots must be exact prefixes of the
final ledger; initial/retreat/retry/calibrated-suffix search admissions must be
present and suffix planning must receive only the remaining 40 s balance.
Python must have RECOVERED attempt evidence and post-failure work/controllers
in the same original timeline. Existing physical/recovery/action/scene/FK/timing
validators remain independent. A failed continuation or missing recovery stays
failed/noncoverage even with valid accounting.

## Fixed Matrix

After clean source commit and software checks, run exactly two serial fresh
worlds without debugger: native calibrated recovery, then Python owned-calibration
recovery, both with this 3 s profile. Retain the same historical RGB-D snapshot,
shared initial admission/nominal geometry/hand/contact/final timing, v2 paired FK,
upright preference, cumulative 40 s budget, independent physics/trace/rotation/
home and strict shutdown. Outer native/Python bounds remain 240/300 s.

No replacement trials, pooling with the old 0.8 s cohort or threshold tuning.
Missing task/result, Stop acknowledgement or owned cleanup stops the matrix.
A terminal failed capture with confirmed cleanup is preserved and the next
declared case proceeds. Record command-window coverage, measured failed-probe
coverage, budget continuity and whole-task/physics separately.

These two development cases do not close repeated reliability/safety, transaction
or cancellation equivalence, carrying rotation, custom OMPL quality/ablation,
intermittent shutdown or clean-reproduction gates. Stable v1.1.0/M2 stays OPEN.

## Reporting Repair Protocol

Initial source retains native capture FAILED while its task/physics and actual
one-recovery continuation succeed; Python capture/task/physics/continuity pass.
The native suffix allowance is rounded to six decimals (difference about
4.96e-7 s), its released-retreat audit incorrectly depends on future suffix
validation, and the target reader expects the frozen initial visual target even
after supported measured recovery. These original failures are not regraded.

The repaired producer emits the exact allowance, explicit released-world local
audit scope and world/base/measured-target projection. Complete-task suffix
validation remains mandatory; the target reader independently validates the
original frozen visual adoption and then recomputes the supported recovery target
without claiming fresh vision. No motion, contact or budget limit changes.

After complete software verification and a clean commit, run a new separate
native/Python pair in reporting_repair_20261014, retaining every original setting
and failure. This is not a replacement or a pooled cohort. An interrupted partial
verification log is not passing evidence; use the completed resume suites instead.

## Observed Outcome

The frozen archive
retains initial FAILED/SUCCESS and independent repaired SUCCESS/SUCCESS captures.
Both repaired cases actually recover once, preserve one original budget start and
pass command-window, continuity, task/physics/home/exit checks. Charged times are
10.768/19.380 s; latest software has 3375 distinct passes. Transient relative
rotations 7.806/19.429 degrees remain explicit. No pooled reliability, precision
or framework ranking is inferred; repeated cohorts and remaining stable gates
are still open.
