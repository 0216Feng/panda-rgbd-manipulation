[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](roadmap.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](roadmap.zh-CN.md)

# Long-Term Roadmap

## v1.2.0 · Moving obstacles

Panda completed 30/30 pick-and-place tasks with moving obstacles in Gazebo, including return home. Ten fast, ten delayed and ten slow crossings yielded 6.89 mm mean placement error. No contact with the crossing obstacle was detected across 2,486,795 observed physics steps.

[Release notes](releases/v1.2.0.md) · [Acceptance](releases/v1.2.0-acceptance.md) · [Results](releases/v1.2-crossings/README.md) · [Reproduction](reproduction.md)

## v1.1.0

Released 15 December 2026. All seven simulation gates closed. Both workflows passed 140 pick-and-place tasks and 20 independent moving-stop checks in total. The planning ablation returned 65/90 successful plans and did not demonstrate an advantage for the custom cost.

[Release notes](releases/v1.1.0.md) · [Reproduction](reproduction.md) · [Acceptance](releases/v1.1.0-status.json) · [Results](../artifacts/baselines/v1.1.0/README.md)

The following material retains the original scope of earlier milestones and experiments. Earlier failures carry no release credit.

See the [project map and delivery goals](delivery-plan.md) for current priorities, exit criteria and experiment stop conditions. The technical milestones below retain their history.

## Objective

Evolve the current ROS2, MoveIt2, and Gazebo portfolio from a reproducible
simulation prototype into a manipulation system that can be transferred to
real hardware and defended with quantitative engineering evidence.

The v1.0 public baseline is released. Work now proceeds through M2 in measured,
source-bound increments without weakening reproducibility, failure retention,
documentation, or the frozen v1.0 evidence boundary.

## Stable Release Handoff

2026-10-24 payload pose control:
the terminal-only SIGINT forwarding defect is reproduced and repaired. The
complete ad34814 qualification retains a Python tipped-object failure. An
explicit Python simulator pose-delta calibration and full placement transform
are implemented; source b105d2f passes 3739 Python cases, a separate pilot and
three new-scene development tasks. All four captures replay independently.
Observed calibration angles remain small, and the new planning fallback was
not exercised physically. Next align the native pose policy, cover the missing
physical conditions, then run the complete frozen cohorts and remaining M2 gates.

2026-10-24 Linux-native logging and qualification:
source 1819e62 passes 3704 Python cases, six source observations and a separate
three-source/six-task qualification; the owned pre-command failure fixture retains
FAILED and completes collection in 14.67 s. The new formal random batch
is interrupted after 25 registered sources, with one original RUNNING, four source
UNRUN and all sixty task positions UNRUN. Independent replay confirms the original
records. Preserve this checkpoint, then run a fresh complete cohort and the remaining
physical/safety, OMPL and reproduction acceptance before stable v1.1.0.

2026-10-18 early-native collector / source I/O:
source ded9fd6, Python 3678 pass. Actual native fixture is UNRUN because its fresh
source fails; exception provenance now identifies active startup-log reading on
the Windows mount. Preserve failure, do not retry/replace it. Next use Linux-native
hot logs with explicit post-close archival, unchanged deadlines/errors and failure
tests, then fresh runtime diagnostics. Underlying filesystem cause is not proven.

2026-10-18 exact decoding repair:
source 77131ee uses full-precision JSON parsing with unchanged equality/tolerances.
Python 3639 and C++ 336 pass; all thirty old inputs pass offline with 180 adjacent
double rejections. A fresh failed-setup physical diagnostic passes. Preserve the
old failure/52 UNRUN; new qualification/full cohort, collector early-failure wait,
unrelated errno 61, wider/OMPL/repro and final release remain separately accountable.

2026-10-18 random runner / retained incomplete cohort:
source 1370128, Python 3639 pass; new qualification passes and thirty sources
freeze. Formal tasks stop at seven successes / one native input-validation
failure, with 52 UNRUN. Exact captured-input C++ replay identifies a one-ULP
default JSON decoding defect (two of thirty inputs); repair exact parsing on a
new candidate, never resume/regrade this cohort. Formal/stable gates stay OPEN.

2026-10-18 source exception provenance / fresh strata:
source 3abcb31, Python 3579 pass. Six no-task observations complete; a separate
three-source/six-task development qualification passes without input reuse.
Original errno 61 failure remains unexplained, not repaired by successes. Next
implement the full 30-world / 60-task random corpus and frozen runner; retain
all original per-backend/stratum thresholds. Wider and stable gates stay OPEN.

2026-10-18 declared changed-world development:
source c41b0a1, Python 3563 pass. Negative-Y source and two tasks pass; center-Y
source fails before snapshot creation, leaving five positions UNRUN. Three
instrumented no-action diagnostics do not reproduce it and are not replacements.
Next record operation/errno/traceback evidence before a causal fix and fresh
same-source qualification. Random/obstacle adapters and stable gates stay OPEN.

2026-10-18 [complete fixed-input cohort v2](../artifacts/baselines/sensor_fixed_v2_20261018/README.md):
source 475bda5, native 10/10 and Python 10/10 with no UNRUN/replacements or
unverified controller/identity/cleanup. Two separate qualifications and twenty
attempts agree with independent replay; Python 3514 pass. This source's fixed
gate passes, not stable acceptance. Next implement/qualify changed-world RGB-D
acquisition and paired random execution, retaining 30 per backend and 9/10 per
stratum. Obstacle/cancel, OMPL ablation, clean repro and fresh final-release-commit
acceptance remain OPEN.

2026-10-18 explicit-sensor full pair:
3484 Python pass. Native/Python normal captures on input b37302d2... both pass
task/physics/home/finite command distances and strict untraced exit, with actual
project SDK maps. Two development captures do not qualify the old frozen input
or repeated reliability. Next version the new-input/sensor cohort protocol while
retaining counts/limits, then qualify/run it without replacements. Wider physical,
OMPL contribution/ablation, clean repro and stable acceptance remain OPEN.

2026-10-18 shared runtime / new RGB-D source:
3465 Python pass. A new action-free acquisition verifies ten original matched
observations, actual project sensor maps with zero TracerPid and strict exit.
Snapshot b37302d2... retains original lineage and derived-world identity, not a
fresh-detection replay or visual 6D claim. Next adopt the shared binder/runtime
in both full normal collectors, then same-source untraced complete-task
qualification. Frozen physical, OMPL quality, clean repro and stable gates OPEN.

2026-10-18 active hand / SDK v4:
3431 Python cases pass, including seven transport fixtures. Eight actual SDK
maps/first admissions/hand exercises pass; candidate exits 4/4, stock 3/4 with
complete failed native Stop stack. Original failures stay. No full-task or stable
gate. Next share explicit binding/identity with fresh action-free RGB-D capture
and both normal collectors, then same-source untraced qualification before frozen
physical cohorts. SDK causal repair, OMPL quality and clean repro remain OPEN.

2026-10-18 explicit SDK sensor binding v3:
3400 Python cases pass. Eight declared positions retain seven successes and one
hand rejection before controller activation, with eight clean SDK exits. Four
stock/three candidate actual maps and unchanged non-plugin XML verified; final
library identity is unverified. v1/v2 remain separate. No reliability or full-task
gate. Next active-controller admission before smoke dispatch, then a new cohort;
untraced full tasks, frozen physical cohorts, quality and stable acceptance OPEN.

2026-10-18 native sensor Stop candidate:
The full pinned native Stop body reproduces three concurrent-call reference hangs
with a substitute worker. Serialized Stop passes three overlap plus two repeated
checks in one CTest suite; plugin registration passes. Optional isolated install,
no default activation or system replacement. No physical cases or formal gate.
Next verify actual SDK-world selection/maps and unchanged strict exit, then
same-source untraced qualification before frozen cohorts. Stable acceptance OPEN.

2026-10-18 SDK interaction evidence:
Eight declared short worlds complete activity/dwell; seven clean exits and one
FAILED shutdown with a complete native sensor-stop stack. All four hand cases
verify actual two-goal exercise and retained child identity. No object pick,
causal repair, cohort pooling or formal gate. Python 3371 pass, unchanged C++ 334
reused. Next reproduce the concurrent Stop hypothesis and validate a scoped fix;
untraced qualification, physical cohorts, OMPL quality and clean repro stay OPEN.

2026-10-16 SDK component evidence:
Three sensors-only and three robot-idle worlds complete live activity, 20 s dwell
and clean exit. Actual maps verify control-plugin isolation and the loaded 8.11.0
core file; no hang/stack or causal repair. A mixed-unit diagnostic is excluded,
raw values/verdicts retained, then separately fixed with 3334 Python cases (334
unchanged C++ reused). No original-world replacements. Next target full graph,
post-task action/request lifetime or longer-duration hypotheses. SDK root cause,
untraced qualification, physical cohorts, quality and stable gates remain OPEN.

2026-10-16 fixed runner offline qualification:
The fixed 10/backend runner is implemented with immutable order, source/runtime
binding, prerequisite rejection, raw gate replay and atomic journals/reports.
3310 final Python cases pass; unchanged C++ reuses 334 cases. Three real CLI paths
retain 20 UNRUN/zero dispatch and reject old evidence without regrading its FAILED.
No physical cohort is started. Next resolve SDK exit and qualify same-source
untraced execution before frozen fixed/random/obstacle/cancel batches. Changed-world
acquisition/adapters, OMPL quality, clean reproduction and stable gates remain OPEN.

2026-10-16 separate Gazebo exit diagnostics:
Startup GDB and failure-only attach permission each complete three physical/home/
clean-exit worlds. No hang or failed-stop stack is captured, and the old untraced
failure is not promoted. Final Python source passes 3253 cases; unchanged C++
reuses 334 cases, not a new execution. Next obtain causal failed-stop evidence;
batch/adapter implementation can proceed offline but larger execution remains
unqualified. Frozen regressions, OMPL quality, reproduction and stable gates stay OPEN.

2026-10-15 finite command clearance and frozen cohorts:
3576 distinct checks pass (3241 full Python + one new manifest check + 334 C++).
8/17 arm commands and 4536/6734 grid samples have finite named world distances;
both physical tasks/home pass. Python Gazebo shutdown remains FAILED with SIGKILL.
The frozen 10/30/30/10-per-backend design does not waive readiness or implement
the batch/adapters. Next diagnose cooperative shutdown before repeated cohorts;
quality, clean reproduction and stable acceptance remain OPEN.

2026-10-15 [same-source native/Python stop qualification](../artifacts/baselines/native_arm_motion_cancel_20261015/README.md):
3540 software cases pass. The initial native source-label failure stays FAILED;
the separately repaired four-world matrix verifies one owned cancel/independent
finite stop and one full normal physical/home/strict exit per backend. Historical
RGB-D input stays explicitly nonfresh with its guarded provenance. No pooled
pick rate or timing ranking. Next freeze sample counts, thresholds and order for
larger fixed/random/obstacle and safe-stop cohorts; quality, clean reproduction
and stable acceptance remain OPEN.

2026-10-15 actual moving-arm cancellation:
3498 software cases pass. Original legacy cancel remains FAILED; a separately
source-bound explicit async capability verifies owned UUID/CANCELED and a 1.02 s
independent stop window, with task/physics still FAILED. Separate normal pick/home/
strict exit passes. No full fault cohort, native parity, foreign TEM arbitration or
physical 60 s timeout claim. Next align native arm cancellation, then freeze larger
safety/fixed/random/obstacle cohorts; quality/reproduction/stable gates remain OPEN.

2026-10-14 owned arm action deadlines:
3445 software cases pass, including real 60 s no-result ROS transport cancellation
with paused ROS time. Separate nominal/actual-recovery Python physics, home and
strict exits pass all 37 arm actions. Failure/unknown-stop interlocks prevent
continuation and late success cannot replace timeout. Remaining
[policy differences](execution_policy_inventory.md) are explicit. Next verify
independent stationarity under actual arm-motion cancellation before formal fault
and larger fixed/random/obstacle cohorts; stable acceptance stays OPEN.

2026-10-14 shared numeric limits:
3405 software cases and four declared complete physics/home/clean-exit captures
pass; both disturbed backends recover once on one original budget. Opt-in request
attempts=1, cap=5 s, planning scales=.15, retry cap=1 and actual outer deadline=240 s
are verified against per-call evidence and the original ledger. Next freeze a
stage/IK/fallback/transaction/cancellation difference inventory before bounded
repeats. This is not ranking or stable acceptance; carrying stability, quality,
clean reproduction and formal gates remain OPEN.

2026-10-14 sustained-load recovery continuity:
3375 software cases pass. Original native reporting failure stays frozen; separate
native/Python repaired captures each recover once and pass complete physics/home/
exit with one original 40 s ledger. Charged times 10.768/19.380 s, transient
relative rotations 7.806/19.429 degrees. No reliability/ranking claim. Next declare
bounded repeats and finish remaining stage/cancellation/deadline alignment;
carrying rotation, custom OMPL quality and stable gates remain OPEN.

2026-10-11 real budget refusal / recovery noncoverage:
two real >=40 s pre-command refusals retain task/physics FAILED with independent
380/372-sample stopped-state audits SUCCESS. Both 8 N pulses finish physical tasks
but do not enter recovery; all four captures remain FAILED. Collection-only
zero-recovery wait fix passes latest 3343 software cases, with no post-fix physics
claim. Next predeclare a matched pulse covering the measured probe/settle window;
do not lower thresholds. Recovery continuity and stable gates remain OPEN.

2026-10-11 cumulative computation allowance:
3305 software cases and two complete nominal physics/home/exit captures pass.
The opt-in common 40 s allowance charges 4.671/17.208 s native/Python, with actual
11/20 controller-call exclusions replayed. Initial interface/build failures and
failed source remain. No actual exhaustion/recovery in this matrix; validate
these stopped-state boundaries next. Transaction/stage/outer-limit matching,
carrying rotation, quality and all stable gates remain OPEN.

2026-10-11 measured FK projection:
3281 software cases pass. Initial v1 native model-root failure stays frozen;
separate v2 native/Python captures pass complete physics/home/exit. Hand/base FK
uses one frozen measurement and correct 0.72 m mounting projection. Python repair
placement error is 15.721 mm; no accuracy/reliability ranking. Next align
transaction/search/recovery budgets before matched repeats; stable gates OPEN.

2026-10-11 bounded Gazebo shutdown diagnosis:
3235 software cases pass. Three actual server-debugger captures pass physics,
home and 19/19 clean exits, but do not reproduce the intermittent failure or
exercise runtime stack capture. Old untraced failure stays frozen; no binary
fix/reliability claim. Keep diagnostics available and next match measured-FK
calibration sampling, then search/recovery budgets. All stable gates stay OPEN.

2026-10-11 Python owned attachment calibration:
3220 software cases pass. Actual calibrated owner and 11 subsequent attached
timed commands replay; no post-calibration private prediction was called.
Three tasks/physics pass, but complete capture states remain SUCCESS/SUCCESS/FAILED
because native-off Gazebo requires SIGKILL after Stop. Preserve this exit failure;
next isolate shutdown and align sampling/search/recovery budgets before matched
repeated cohorts. Carrying rotation and all formal stable gates remain OPEN.

2026-10-11 node-owned action clients:
installed SDK component self-lock is reproduced with a same-thread stack;
node-owned retention avoids that pattern. 3180 software cases and three
untraced complete physical controls pass, with arm/hand creation counts 1/1.
No whole-task causal/reliability claim. Next align Python owned attachment;
carrying rotation, matched policies and all formal stable gates remain OPEN.

2026-10-11 bounded native stack diagnostics:
3156 software cases pass; actual activation/independent inferior cleanup is
verified. Original hang is not reproduced in three instrumented tasks; one GDB
exit failure remains. No native binary fix or reliability claim. Independently
test SDK client lifetime next; all matching/stability/formal gates remain OPEN.

2026-10-11 native measured attachment:
3131 software cases pass; one calibrated physical/home/clean-exit activation
executes the audited replacement suffix. Initial failure remains; the repair
matrix stops on a 240 s missing-terminal native-off control. Diagnose the native
hang before new controls. Python owner matching, stability and formal gates OPEN.

2026-10-11 production readiness transport:
3084 software cases pass, including seven real ROS transport checks using the
actual native readiness function and fixed deadlines. Two shared-timing complete
physical controls pass. This closes component timeout coverage, not complete-task
fault acceptance or matching; calibration, carrying rotation and formal gates OPEN.

2026-10-11 lifecycle development recheck:
3071 software cases and six complete physical/home/clean-exit controls pass.
Actual inactive-to-active controller polling is recorded; query timeout recovery
and Gazebo hang root cause were not exercised/proved. Prior failures remain;
calibration, matched budgets, transient rotation and formal stable gates stay OPEN.

2026-10-09 shared final timing activation:
3059 software cases pass; native shared complete control passes, native legacy
and Python shared complete captures fail on lifecycle read/Gazebo shutdown.
Actual common command time law verifies but activation/reliability is not closed.
Repair lifecycle boundaries before repeated controls; calibration/formal gates OPEN.

2026-10-09 upright-cost pilot:
12 complete attempts and 3024 software cases pass. Python meets the frozen
descriptive rotation target; native fails it. Keep opt-in/default behavior and
all samples. Next align calibration/arm timing and address residual native motion;
formal safety/reliability and custom OMPL quality gates stay OPEN.

2026-10-09 receipt-aligned rotation controls:
2985 software cases and both complete controls pass. Relative motion persists
despite sampled bilateral contact; upright candidates are feasible but not selected.
Next perform within-backend upright-preference ablation without removing candidates
or loosening checks. Calibration/timing/budgets and formal gates remain OPEN.

2026-10-09 initial model/state/scene controls:
both complete controls and 2958 software cases pass. Initial matching prerequisites
verify; investigate the measured carrying tilt using existing hand/contact telemetry,
then align calibration/timing/budgets. No framework ranking or stable promotion.

2026-10-07 initial admission repair diagnostics:
2936 software cases pass; four source-separated complete capture failures stay frozen.
Align SRDF generation and investigate physical toppling next, without loosening
exact input or uprightness guards. Full comparison and stable gates remain OPEN.

2026-10-07 controlled RGB-D input repair:
shared immutable perception input now passes complete Python/native controls;
2890 software cases pass. Keep the original timeout and distinct source commits.
Next align measured start/authoritative active scene, then calibration and arm
timing/search/recovery budgets. Do not promote this prerequisite to stable acceptance.

2026-10-06 shared nominal geometry integration:
2863 software cases and two independent complete Python/native controls pass.
Nominal target geometry/axes and strict Cartesian settings are shared, not
perception packets, measured start/scene snapshots, attachment calibration or
arm timing/budgets. No framework ranking or matched-cohort claim. Continue
actual input/calibration/start/scene/timing/budget alignment before comparisons.

2026-10-06 clock/octet source-fault repair:
2823 distinct software cases and all five complete development capture checks
pass. Positive recovers; four fault tasks/physics remain FAILED with verified
stop/readback/clean exit. All original failures remain frozen. No physical
deferred-clock event was observed; component catchup proof is separate. Next
match calibration/starts/scenes/geometry/budgets, then repeated formal cohorts.

2026-10-06 first complete-task source fault matrix:
2796 distinct software cases pass; all five complete captures remain FAILED.
Four actual source rejections retain passing stop/clean-exit partial evidence,
but octet YAML representation rejects independent authority readback. Positive
control stops on strict joint/clock freshness after rollback. Repair these
producer/sampling boundaries without regrading old results or relaxing gates.

Current prerequisite: [native recovery source RPC boundary](native_recovery_source_rpc.md).
2769 distinct software cases pass, including real DDS deadline/malformed-source
checks at the runtime's shared read-only acquisition. A separate
positive 8 N physical integration
passes full recovery/home/clean exit. Component checks do not close runtime
source-fault acceptance or any matched/repeated stable gate.

2026-10-06 native recovery repair matrix:
2760 distinct software cases and the source-fixed normal / real 8 N / real
16 N complete captures pass. Both faults execute one fresh native recovery;
old failures remain frozen. Source-RPC faults, calibration/start/scene/budget
matching, repeated cohorts and stable gates remain OPEN.

Current integration: [bounded native recovery continuation](native_recovery_continuation.md).
2752 software cases pass. Separate failed-attempt, retreat and fresh nominal
contexts, independent stop acknowledgement and a new measured probe are implemented.
The first physical matrix
passes normal placement; both real disturbances fail fresh-task open-hand audit
after stopping/retreat. Retain these failures and repair singleton hand planning
and explicit verifier contexts before a new matrix. Stable gates remain OPEN.

2026-10-05 native probe repair matrix:
2727 software cases pass; normal physical placement and both real failed-probe
rollback checks pass at a new source boundary. Fault task/physics remain FAILED.
Original failures stay frozen. Next: native reapproach, reprobe and continuation;
matched/repeated and stable acceptance gates remain OPEN.

Current opt-in runtime prerequisite: [native measured lift probe and rollback](native_lift_probe.md).
2710 distinct software cases pass after retained fixture/historical-replay failures.
Real normal/8 N/16 N captures are predeclared separately; rollback diagnostics
cannot promote task failure or close native reapproach/continuation and stable gates.

Current component prerequisite: [native recovery admission](native_recovery_admission.md).
2657 distinct software cases pass; the initial harness failure is retained.
No native runtime recovery or physical sample exists at this boundary. Next:
actual observation/rollback/reapproach/reprobe/continuation integration.

Current development checkpoint: [native planned-open approach admission](native_planned_open.md).
The precision-fix source passes 2526 software cases and one normal physical
capture; the earlier complete-capture failure stays frozen. Native recovery,
matched comparison and stable acceptance remain open.

Development checkpoint, 2026-10-05: refreshed recovery admission
passes normal and actual 8 N/16 N probes, including fresh private admission of
each executed recovery reapproach. Next: native admission/recovery alignment,
then source-RPC faults and matched/repeated acceptance. No stable gate changes.

Development checkpoint, 2026-10-05: [planned-open preclose admission](planned_open_preclose.md)
passes normal and actual 8 N/16 N recovery probes at one frozen Python source.
Native and refreshed recovery-geometry admission, source-RPC fault probes and
matched/repeated acceptance remain open; no stable release is promoted.

Development work, 2026-10-04: [shared target-preserving contact phases](shared_payload_contacts.md)
are opt-in in Python/MTC. Runtime captures and remaining rollback/calibration
alignment are prerequisites, not closure of the controlled-comparison gate.

Development prerequisite, 2026-10-04: [native execution scene readback](execution_scene_readback.md)
adds bounded payload ownership/transform/touch-link and named ACM verification
before controller commands. Actual captures and their failures must be retained;
this does not close the unmatched Python/MTC contact-policy or stable M2 gates.

After completing each stable version, write and link the next version's English
and Chinese acceptance plans before starting its formal acceptance runs.
Release candidates (RCs) and development checkpoints do not count as completed
stable versions.

The next-version acceptance targets are a required stable-release closeout
deliverable, completed before proceeding with next-version development. For
each gate, record the prior stable baseline, new target, verification method,
planned sample size, and evidence output location; separate mandatory gates
from optional enhancements. Development checkpoints update progress and gaps,
not the formal acceptance thresholds automatically.

Each next-version plan must define:

- Version objectives, deliverables, and explicit exclusions.
- Quantitative pass thresholds, scenarios, sample sizes, and regression requirements.
- Failure criteria, safety constraints, and retained raw evidence.
- Reproduction steps, documentation, and demonstration deliverables.
- Remaining gaps, implementation order, and completion criteria.

The stable-release closeout must include the frozen version/tag, an acceptance
result-to-evidence checklist, known limitations, and a link to that next-version
plan. If any mandatory gate is open, retain RC status and continue the current
version instead of treating the handoff as completed.

Keep prior stable source, acceptance plans, and experiment records frozen;
never declare a pass by changing historical thresholds. First complete the
[v1.1.0 acceptance plan](releases/v1.1.0-acceptance.md), then plan v1.2.0.
Uploading to GitHub still requires separate authorization.

## Current Baseline

- ROS2 Jazzy package with modular perception, grasp generation, planning,
  execution, monitoring, and validation nodes.
- Franka Panda simulation with MoveIt2, OMPL, ros2_control, and synchronized
  two-finger contact grasping in Gazebo Harmonic.
- Marker-based and markerless RGB-D target localization with tf2 conversion.
- Static and dynamic obstacle handling, remaining-path state validation,
  cancellation, and measured-state replanning.
- Fresh-world benchmark runners with raw failures, source/config fingerprints,
  CSV/JSON/Markdown/SVG output, and independent Gazebo scoring.
- Bilingual public documentation, screenshots, animation, and Gazebo video.
- A separate C++17 package with a reusable trajectory-quality library, online
  observer, gtest coverage, ROS graph integration, and benchmark export.

The current system is simulation-only. Gazebo ground truth participates in
online payload monitoring and scoring, the main execution pipeline is Python,
and no hardware calibration or safety case has been completed.

M1 is complete at the frozen v1.0 boundary. M2 now has verified increments for
the C++17 trajectory observer, Panda Jacobian grasp diagnostics, and dual-channel
PlanningScene clearance scoring over combined OMPL/Cartesian candidate paths.
Local runtime smokes now separate support-surface clearance from obstacle
clearance and have exercised a policy-dependent rank change in a center-barrier
scene. Source-bound artifacts now cover the 90-trial cross-family matrix and a
3/3 center-barrier full-chain plan-only baseline. A standalone native C++ MTC
task now resolves the named OMPL planner and produces a source-bound solution.
These remain planning and ablation evidence rather than a new physical
reliability claim.

## Milestones

### M1: Trusted Physical Simulation Loop

Status: complete in v1.0. The immutable acceptance evidence remains tied to
source revision `2fa0440`.

- Freeze one candidate source revision.
- Run fixed 10 and seeded random 20 RGB-D physical acceptance batches.
- Retain all failed rows and report Wilson confidence intervals.
- Complete representative static-obstacle and safe-stop evidence.
- Keep planning success separate from independently validated physical success.

Acceptance: fixed 10/10, randomized success at least 85%, mean RGB-D position
error at most 10 mm, mean placement error at most 50 mm, and final tilt at most
15 degrees.

### M2: Algorithm Depth and C++ Mainline

The native cancellation checkpoint
verifies owned UUID/terminal software semantics and a separate normal physical
regression. The separate measured-motion checkpoint
verifies one actual native hand cancel and independent stop window, retains its
initial shutdown failure and separately verifies normal physical execution.
Full fault/task parity remains open;
this is not a new release candidate or stable milestone.

Status: in progress. Metric collection has moved to a C++17 observer while task
management and MoveIt command ownership remain on the validated Python path.

- Migrate task management, MoveIt calls, and metrics to C++17 in measured steps.
- Add a MoveIt Task Constructor comparison pipeline.
- Compare sampling, optimization, and industrial motion methods such as OMPL,
  STOMP, and Pilz where supported.
- Score grasp candidates using manipulability, joint-limit margin, obstacle
  clearance, path length, and smoothness.
- Add Jacobian conditioning, singularity, and joint-jump diagnostics.

Current checkpoint: Panda Jacobian diagnostics, named score profiles, signed
PlanningScene clearance, and a planning-only fresh-world runner are implemented
and tested. A source-bound 3-scenario x 3-planner artifact records 6/9 strict
prevalidations; all three recovery-only candidate sets fail closed. Its fixed
candidate ablation changes 1/6 selections and raises mean selected clearance
from 5.3 mm to 7.4 mm. Explicit OMPL, Pilz, and STOMP pipeline selection is now
integrated. A planning-only smoke produced 3/3 strict baseline candidates; a
center-barrier comparison retained OMPL success, rejected all penetrating Pilz
PTP paths, and retained STOMP non-convergence. The expanded source-bound matrix
now contains 90 planning trials across 30 seeded obstacle scenes: OMPL achieved
16/30 strict prevalidations, Pilz 10/30, and STOMP 11/30. The matrix exposed a
strict-gate directional bias: every planner passed 10/10 negative-Y scenes;
29/30 positive-Y trials produced recovery-eligible candidates but none passed
the strict direct-contact gate. Across the full matrix, 37 trials were strict,
46 required bounded recovery, and 7 were hard failures. The sample-size and
metric/ablation portions of the M2 acceptance gate are complete. A new
execution-disabled full-pipeline mode now carries virtual robot state through
approach, lift, placement, retreat, and return-home planning. Its fixed baseline
completed the entire chain. After adding explicit PlanningScene readiness,
bounded branch sampling, and an unobstructed terminal goal, a source-bound
center-barrier baseline completed the strict full chain in 3/3 fresh worlds with
no downstream failures. A source-bound three-family expansion then completed
2/3 strict full chains: center and negative-Y passed, while positive-Y retained
a bounded-recovery downstream failure after all 12 grasp branches fell below
the 0.98 contact-path threshold. Repeated/jittered scenario coverage and a
richer grasp-approach family remain open. The native C++ MoveIt Task Constructor
path now covers a fixed-state single-stage smoke and a three-stage pre-grasp,
transfer, and return-home task; the latter produced one RRTConnect solution in
0.300 seconds without Gazebo or controller execution. A subsequent isolated
collision-scene increment retains 3/3 barrier smokes with blocked direct
transfer and independent dense full-robot trajectory audits, plus single-goal
and no-scene regressions. The next increment imports the shared baseline scene
and retains 3/3 complete ten-motion-stage MTC manipulation plans, with Cartesian,
gripper, loaded-payload, attach/detach, placement, and home checks. It is not yet
a Gazebo-equivalent task. A subsequent
[static-world increment](../artifacts/baselines/m2_mtc_gazebo_geometry_20260927/README.md)
imports the actual SDF box/plane collision snapshot, physical Panda mounting,
and model-resource fingerprints. Three repetitions per challenge family pass
the full task audit; the unsafe legacy place goal fails closed. Five bounded
pitch families and eight yaw samples improve directional planning coverage
without disabling collision gates. The selected direct transfers are unblocked,
so this cohort does not establish new detour behavior or physical reliability.
Exact-scene controlled comparison with the Python path, jittered/repeated
coverage beyond smoke scale, sensor-driven candidates and physical MTC
execution remain open before M2 is considered stable. This limited static SDF
import is not live Gazebo or sensor-scene equivalence.

The next [shared-scene checkpoint](../artifacts/baselines/m2_shared_collision_scene_20260927/README.md)
adds an opt-in exact-SDF Python scene profile. Three actual MoveIt readbacks
match geometry and live collision-model hashes, validate the floor and preserve
task-owned attachments/ACMs. Three native MTC regressions and three separate
default-scene physical regressions pass; an earlier 120-second timeout is kept.
Initial joints, candidate families, planning settings and budgets are not yet
matched, so this closes the geometry prerequisite only, not the controlled
framework-comparison or MTC-execution gates.

The [explicit virtual-state checkpoint](../artifacts/baselines/m2_virtual_joint_state_20260927/README.md)
now preserves fingers through Python arm plans, audits opt-in hand sweeps and
starts virtual return-home at the preceding retreat endpoint. Both frameworks
read back the same nine-variable home and opening. Exact-scene Python completes
2/3 full plans, retaining positive Y recovery timeout; MTC regression passes
3/3 and a live finger collision negative control passes. One separate default
RGB-D physics regression passes. Closing/release targets, TCP/candidates, object
contact policy, settings and budgets still differ. Diagnose the positive Y
branch and close these protocol differences before a controlled repeated/
jittered comparison or MTC physical execution claim. M2 remains in progress.
All three Python logs expose clearance server exit `-11` even when the pipeline
finishes. Healthy-service acceptance is 0/3. Diagnose and fix the scoring service
and fail-closed reporting first; raw planning successes alone cannot pass M2.
The subsequent [plane-clearance repair](../artifacts/baselines/m2_plane_clearance_20260927/README.md)
reproduces the FCL/libccd crash, passes actual two-sided plane/attached-body
controls without removing the original collision plane and terminates tasks on
missing scoring evidence. The repaired exact-scene cohort has finite scoring
responses and no service-crash logs in three trials; full planning remains 2/3
with positive Y approach recovery failing. A separate scored RGB-D physical
regression passes 1/1. Runtime checks pass 573; the intermediate cache-sharing
0/3 remains source-separated. Next: positive Y branch diagnosis and closing the
task-policy differences, not declaring a reliability or stable M2 improvement.

Acceptance: at least 90 planning experiments, planner comparisons covering
success, time, length, smoothness, and minimum clearance, plus one ablation.

### M3: Production-Oriented Software Architecture

- Update PlanningScene or OctoMap from live RGB-D point clouds.
- Use MoveIt Servo for bounded short-horizon correction and obstacle response.
- Separate `simulation` and `real_robot` execution backends.
- Add lifecycle management, watchdogs, timeouts, emergency-stop integration,
  speed limits, and explicit recovery states.
- Formalize QoS, TF, synchronization, rosbag replay, parameter layering,
  clang-format, clang-tidy, gtest, pytest, and CI.

Acceptance: no more than eight core commands from clean environment to demo;
automated unit/integration/system checks; every failure has a stage, code, and
replayable log.

### M4: Real-Robot Migration

- Obtain supervised access through a laboratory, makerspace, internship, or
  rental before considering hardware purchase.
- Calibrate intrinsics, distortion, eye-to-hand or eye-in-hand transform, TCP,
  and robot base.
- Integrate one supported commercial six- or seven-axis arm.
- Measure joint tracking, end-effector error, latency, and repeatability.
- Enforce real workspace, velocity, acceleration, collision, and e-stop limits.

Acceptance: at least 20 real grasp trials, retained success/failure videos,
calibration report, error statistics, and simulation-to-hardware comparison.

### M5: Motion Control and Contact Tasks

- Implement one of impedance, admittance, or hybrid force/position control.
- Validate kinematics or dynamics with Pinocchio, KDL, or TRAC-IK.
- Add one contact-rich task such as insertion, button pressing, drawer motion,
  or surface following.
- Quantify peak force, tracking error, steady-state error, and stability.

### M6: One Advanced Specialization

Choose one: constrained/task-and-motion planning, 3D instance segmentation and
6D pose, learning-based grasp generation, or industrial integration with PLC,
Modbus, cycle-time, and recovery requirements.

## Evaluation Matrix

| Area | Scope | Minimum samples | Metrics |
| --- | --- | ---: | --- |
| Perception | fixed/random targets | 30+ | detection, XYZ error, latency |
| Planning | 3 planners x 30 scenes | 90+ | success, time, length, smoothness |
| Static obstacles | three barriers | 30+ | collision, clearance, detour rate |
| Dynamic obstacles | multiple speeds | 30+ | stop, replan, collision-free rate |
| Physical grasp | fixed/random targets | 30+ | dual contact, lift, drop rate |
| Placement | multiple destinations | 30+ | error, tilt, drag rate |
| Recovery | injected failures | 20+ | recovery, attribution, safe stop |

Every report should include sample size, success rate, 95% confidence interval,
mean, standard deviation, failure classes, and replayable log references.

## Delivery Rules

- Maintain README, architecture decisions, CSV/Markdown/SVG evidence, demo
  video, and bilingual technical documentation.
- Prefer stability, reproducibility, and explainability over adding buzzwords.
- Change one dominant failure mode at a time and validate on a small cohort
  before expanding the matrix.
- Never use one successful run as a headline reliability metric.
- Prioritize C++, hardware, calibration, safety, and recovery before YOLO, VLA,
  reinforcement learning, or dual-arm expansion.
- Every automated success must pass both software-state and physical-outcome
  validation.
