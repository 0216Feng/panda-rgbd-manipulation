[English](CHANGELOG.md) · [简体中文](CHANGELOG.zh-CN.md)

# Changelog

## [1.3.0](docs/releases/v1.3.0.md) · 2026-12-17

Staged planning solved all 40 tasks. Median integral cost fell 40.81% across 24 barrier pairs against stock RRTConnect. Mean cost evaluation time fell 72.56%.

## [1.2.0](docs/releases/v1.2.0.md) · 2026-12-15

Panda completed 30/30 pick-and-place tasks with moving obstacles in Gazebo, including return home. Ten fast, ten delayed and ten slow crossings yielded 6.89 mm mean placement error. No contact with the crossing obstacle was detected across 2,486,795 observed physics steps.

Added depth-based obstacle prediction, measured-stop replanning, per-step obstacle monitoring and independent replay of 102 fault cases.

## [1.1.0](docs/releases/v1.1.0.md) · 2026-12-15

Released 15 December 2026. All seven simulation gates closed. Both workflows passed 140 pick-and-place tasks and 20 independent moving-stop checks in total. The planning ablation returned 65/90 successful plans and did not demonstrate an advantage for the custom cost.

Adds full C++/MTC execution, paired comparisons, startup scene delivery checks, simulation clock initialization and staged regression validation.

## [1.1.0-rc.19](docs/releases/v1.1.0-rc.19.md) · 2026-10-28

Historical recovery candidate.

## [1.1.0-rc.18] - 2026-10-04

Local owned-hand cancellation candidate; not stable v1.1.0.

- UUID-bound cancellation acknowledgement and canceled-terminal wall deadlines,
  unknown-stop interlock and late callback rejection in the shared hand mode.
- Measured dual-finger motion trigger and independent post-terminal stationarity
  observation; expected task failures remain failed.
- Retain both earlier probe failures and a separate complete RGB-D pick pass,
  with frozen verifiers and 799 source bindings across separate attempts.
- 1,885 software checks / 1,876 distinct cases pass; no formal cohort or ranking.

## [1.1.0-rc.14] - 2026-10-03

Local diagnostic/optimization candidate; not stable v1.1.0.

- Default-off single-copy evaluation with exact sampled parity and independent
  audits. Twelve paired Release attempts: 15 call pairs, 6.9059% median metric-
  duration reduction, 106,550 parity checks without differences. Plans 3/6 in
  both modes; every barrier transfer remains failed. No obstacle-quality claim.
- Strict single-copy archive checks 342 Git bindings and 30 native reports;
  bilingual analysis and two PNG/SVG plot pairs preserve all failures.
- 1,111 packaging checks pass (1,105 distinct); runtime prechecks remain 1,075.
- Default-off, request-local bounded exact-state metric cache with sampled
  fail-closed parity validation. The frozen 12-attempt diagnosis is negative:
  plans 1/6 in each mode, hit rate 7.77%, median metric-duration reduction
  -3.4112%. Preserve all failures, typed counters, bilingual report and plots.
- Strict archive verification checks 329 Git bindings and 30 native reports.
  Cache failure, historical build boundaries and thresholds remain unchanged.
  No pooling, general performance, physical result or stable gate completion.

## [1.1.0-rc.13] - 2026-10-01

Local evidence/diagnostic candidate; not stable v1.1.0.

- Complete 90-attempt conditioning study with bilingual plots: 64 audited plans,
  failed descriptive targets and all failures/insufficient margins preserved.
- Typed nested callback timing/counters and a separate six-attempt frozen study:
  control 3/3, custom 1/3; substantial computation motivates further profiling.
- 967 packaging checks pass (961 distinct); 2,357 Git source bindings across two archives.
- No pooling, cache fix, general improvement, physics or stable-acceptance claim.

## [1.1.0-rc.12] - 2026-10-01

Local native-planning candidate; not stable v1.1.0.

- Actual opt-in OMPL conditioning objective and bounded hard constraints;
  retain collision/path constraints and independent trajectory audits.
- Common original/control/custom metrics, typed exact/approximate diagnostics,
  explicit PRM optimization stopping and source/model/installed bindings.
- 868 checks pass (862 distinct cases); three archives verify 287 Git bindings.
- One-seed PRM barrier comparison passes all modes. Retain RRTstar obstacle
  failure and dirty exploration; no general improvement or physical claim.
- Formal ablation, controlled full-task comparison, physical cohorts and clean
  reproduction stay open. Next stable acceptance is planned after stable completion.

## [1.1.0-rc.11] - 2026-10-01

Local MTC execution/lifecycle candidate; not stable v1.1.0.

- Measured-state RGB-D MTC controller adapter: complete ten-motion physics task.
- Opt-in headless lifecycle repair; GDB identifies prematurely unloaded Pilz
  sequence capability. Guard actual enabled libraries; no signal suppression.
- Frozen confirmations: 3/3 physics and strict shutdown, 17/17 clean processes.
- 761 software checks pass; retain nine strict exploratory failures, including
  one task timeout, separately. Thirteen manifests verify 1791 Git bindings.
- Bilingual evidence, BSD provenance and source reconstruction; GUI/CLI,
  controlled comparison and formal acceptance remain open.

## [1.1.0-rc.10] - 2026-10-01

Local clearance/TCP candidate; stable M2 and MTC execution remain open.

- Explicit TCP and virtual-state loaded placement branch diagnostics.
- Optional measured clearance gate on strict/recovery selection; remeasure
  bounded alternatives and retain rejection history without stale flags.
- Runtime 613 checks, packaging 615; exact-SDF full plans 3/3, expected 1 m
  clearance rejection, independent default-scene RGB-D physics 1/1.
- Final physical regression: 128.66 mm lift, 0.99 mm placement error; small
  sample only, not a reliability claim or whole-path margin certificate.
- Preserve TCP/pitch failures and immediate-pruning 2/3; 2011 Git file bindings.
- Bilingual stable-to-next-version acceptance handoff and recorded-run captions.
- Keep synthetic graph SIGINT cleanup errors explicit; clean shutdown is open.

## [1.1.0-rc.9] - 2026-09-27

Local repair candidate; M2 and physical MTC acceptance remain open.

- Reproduce FCL/libccd distance SIGSEGV and preserve its original backtrace.
- Evaluate actual infinite-plane geometry without removing the collision floor.
- Fail closed on scoring loss, nonfinite results and missing closest pairs;
  preserve virtual fingers and isolate score points from cached arm trajectories.
- Live ±50/±5 mm plane controls, finger negative control and scene cleanup pass.
- Runtime 573 software checks and installed synthetic ROS graph pass.
- Repaired exact-scene full planning 2/3, retaining positive Y recovery failure;
  finite scores in all three trials, no native scoring-crash log.
- Separate scored RGB-D physics 1/1: 127.7 mm lift, 2.26 mm placement error.
- Retain the intermediate cache-sharing 0/3 and development probe failures;
  504 Git-bound files, bilingual notes. No new reliability or speed claim.

## [1.1.0-rc.8] - 2026-09-27

Local candidate; explicit virtual hand state, not a stable M2 comparison.

- Preserve finger values across arm-only endpoints and virtual return-home.
- Add opt-in whole-robot, 1 mm hand sweeps with a total five-second deadline;
  validate opening before candidates, reject late callbacks after failure.
- Native MTC reads back all nine actual initial variables.
- Runtime 545 software tests; packaging 547; installed synthetic graph passes.
- Python exact-scene full planning 2/3, retaining positive Y timeout; independent
  MTC regression 3/3 with 1995 audited states and a real finger collision probe.
- All three Python logs expose clearance server exit `-11`; recorded planning
  successes do not satisfy healthy-service acceptance (0/3). Known defect retained.
- Separate default RGB-D physical regression 1/1; not a reliability guarantee.
- Bilingual evidence and 531 source bindings; controlled task policies,
  repeated/jittered coverage and MTC physical execution remain open.

## [1.1.0-rc.7] - 2026-09-27

Release candidate, queued locally; shared geometry prerequisite, not MTC physics.

### Changed

- Opt-in exact SDF collision scene on the Python path, with live collision-model,
  floor and attachment/ACM ownership readbacks.
- Repeating scene diffs preserve task attachments and do not restore stale ACMs.
- Timeout reports prefer latest task activity over stale startup `WAITING` text.
- Bilingual source-bound evidence, retained prior timeout and separate budgets.

### Validation

- `524` colcon-reported tests, zero errors/failures/skips; installed graph passed.
- Three exact readbacks, one legacy regression and three audited MTC plans pass.
- Separate default RGB-D physics passes 3/3 under an explicit 180 s budget;
  earlier 120 s timeout retained. Small fixed-scene regression, not a new
  reliability result or exact-scene physical gate. Controlled task policy and
  MTC controller execution remain open.

## [1.1.0-rc.6] - 2026-09-27

Release candidate, queued locally; static-world planning only.

### Added

- SDF collision box/plane import with physical Panda mounting, native shape
  readback and independent floor probes; reject unsupported geometry/frames.
- Portable fingerprints for effective collision URDF, installed mesh files
  and planning configuration. Frozen worlds, scrubbed logs and failure retained.
- Bounded grasp pitch/yaw alternatives with upright payload placement audit.
- Bilingual evidence and reproduction for all fourteen same-source attempts.

### Validation

- `495` colcon-reported tests, zero failures/skips; installed ROS graph passed.
- Nine challenge plans, baseline world goal and three regressions passed; one
  unsafe legacy goal correctly rejected. Selected world transfers are unblocked,
  not new detour evidence. Physical execution and controlled comparison open.

## [1.1.0-rc.5] - 2026-09-27

Release candidate, queued locally; MTC execution remains disabled.

### Added

- Native MTC ten-motion-stage pick/place planning with shared baseline scene,
  Cartesian motions, gripper goals, loaded transfer and payload attach/detach.
- Independent dense full-robot and Cartesian audit, narrow/restored contact
  permissions, payload continuity, planned placement and return-home checks.
- Bilingual, source-bound evidence for three complete runs and two regressions.

### Fixed

- TCP palm clearance, attached-object place IK frame and SRDF named-open target.
- Nonfinite runtime bounds and incomplete manipulation result rejection.

### Validation

- `437` colcon-reported tests, zero failures/skips; installed ROS graph passed.
- All three full manipulation plans and two regressions passed. Planning only,
  not physical reliability. Gazebo parity and controlled comparisons remain open.

## [1.1.0-rc.4] - 2026-09-27

Release candidate, queued locally; M2 is not promoted to stable.

### Added

- Execution-disabled full-task planning with scene readiness and bounded
  branch/recovery validation; retain the positive-Y full-chain failure.
- Native C++ MTC single-goal, serial multistage and isolated collision-scene
  smokes with source/package provenance and independent trajectory auditing.
- Bilingual evidence for full-chain and MTC increments.

### Fixed

- GitHub homepages show inline animated Gazebo previews and clearly separate
  MP4 downloads from unsupported inline playback.
- Explicit MTC stage timeouts and finer OMPL collision-check resolution.
- Runtime C++ source line endings are pinned to LF for reproducible hashes.

### Validation

- `407` colcon-reported tests, `0` failures, `0` skipped; installed synthetic
  ROS graph and C++ metrics smoke passed.
- MTC collision increment: three barrier and two no-scene regressions passed,
  with execution disabled. Not a physical reliability measurement.
- MTC Cartesian/gripper semantics, Gazebo parity and full-task comparison remain open.

## [1.1.0-rc.3] - 2026-09-22

Release candidate, queued for later batch publication.

### Added

- Deterministic workspace jitter for controlled challenge scenes, preserving
  target-to-obstacle geometry while varying the robot workspace pose.
- A 90-trial planning-only matrix across 30 seeded scenes and OMPL/RRTConnect,
  Pilz/PTP, and STOMP.
- Scenario-family aggregation with Wilson intervals and immutable result-file
  provenance.

### Fixed

- Unbounded collision-clearance sentinels are excluded from physical-distance
  statistics instead of rendering as enormous numeric values.
- JSONL evidence is pinned to LF line endings for cross-platform hash checks.

### Validation

- `371` colcon-reported tests, `0` failures, `0` skipped.
- Planning-only strict prevalidation: OMPL 16/30, Pilz 10/30, STOMP 11/30;
  overall 37/90 (41.1%, 95% Wilson CI 31.5%-51.4%).
- Directional limitation retained: all three methods passed negative-Y scenes
  10/10 and failed positive-Y scenes 0/10.
- Physical execution for this matrix: disabled.

## [1.1.0-rc.2] - 2026-09-22

Release candidate, queued for later batch publication.

### Added

- Explicit MoveIt planning-pipeline selection for OMPL, Pilz Industrial Motion
  Planner, and STOMP while retaining OMPL as the execution default.
- A resumable `--planning-family-suite` matrix keyed by pipeline, planner, and
  scenario, with pair-separated CSV/JSON/Markdown/SVG reporting.
- Bilingual ADR and source-bound integration evidence for obstacle-free and
  center-barrier family comparisons.

### Fixed

- Target collision removal is now maintained throughout contact-approach
  prevalidation, closing a PlanningScene startup race that could make the
  target object block its own grasp.
- GitHub README previews use animated GIF playback with separate H.264 links.

### Validation

- `366` colcon-reported tests, `0` failures, `0` skipped.
- Planning-only family integration: obstacle-free 3/3 strict; center barrier
  1/3 strict, with penetrating Pilz paths and STOMP non-convergence retained.
- Physical execution for this matrix: disabled.

## [1.1.0-rc.1] - 2026-09-22

Release candidate, queued for later batch publication.

### Added

- C++17 trajectory-quality metrics and PlanningScene clearance evaluation.
- Explainable grasp ranking using joint margin, Jacobian isotropy, path cost,
  continuity proxies, and measured obstacle clearance.
- Fresh-world planning-only grasp benchmark with source fingerprints,
  checkpoint/resume, planner comparison, and fixed-candidate ablation.
- Lightweight animated Gazebo previews that play directly on GitHub README.

### Changed

- Recovery-only grasp candidates now fail closed in planning-only evidence.
- Public M2 evidence reports 6/9 strict prevalidations and retains all failures.

### Validation

- `359` colcon-reported tests, `0` failures.
- Planning-only 3-scenario x 3-planner matrix, physical execution disabled.

## [1.0.0] - 2026-09-13

- First stable simulation portfolio release.
- Frozen physical evidence: fixed RGB-D 10/10, seeded-random RGB-D 20/20,
  representative obstacles 3/3, and one bounded wrench safe-stop trial.
- Full release notes and evidence: [`docs/releases/v1.0.0.md`](docs/releases/v1.0.0.md).

[1.1.0-rc.1]: docs/releases/v1.1.0-rc.1.md
[1.1.0-rc.2]: docs/releases/v1.1.0-rc.2.md
[1.1.0-rc.3]: docs/releases/v1.1.0-rc.3.md
[1.0.0]: docs/releases/v1.0.0.md
