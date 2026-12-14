[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Explicit Virtual Joint State Checkpoint

Runtime source: `2240ffa61e6e8c21d70a7b6bfc645313aef53536`, 2026-09-27.
This closes a planning-state prerequisite, **not** the controlled Python/MTC
comparison or MTC physical execution gate. All failures remain in denominators.

| Independent evidence | Result | Scope |
| --- | ---: | --- |
| Python exact-scene full virtual chain | 2/3 | Center and negative Y pass; positive Y times out at approach recovery |
| Separate center development regression | 1/1 | Not pooled with the three-scenario cohort |
| Native MTC exact-scene planning | 3/3 | Ten motion stages each; 1995 dense audited states total |
| Live finger negative control | pass | 13 valid opening states; a request-only sphere causes actual finger collision |
| Separate default RGB-D physics | 1/1 | 127.2 mm lift, 0.54 mm placement error, 0.55 mm perception error |
| Runtime software / installed graph | 545 / pass | 539 pytest, five gtest and the CTest report; graph is synthetic only |

Python's three planning wall times are 62.8, 180.4 (timeout), and 45.7 s.
Its Wilson 95% success interval is 20.8-93.9%. MTC native planning/audit times
are 0.956, 1.096 and 0.790 s. **These clocks and tasks are not comparable.**
The separate physical run takes 128.7 s under an explicit 180 s budget; one
success has a 20.7-100% interval and establishes no new reliability guarantee.
MTC's selected direct transfers are unblocked: no new detour claim is made.

All three Python trial logs also record `trajectory_clearance_server` exiting
with code `-11`. Two pipelines finish despite this loss of clearance scoring;
the 2/3 count is the recorded planning verdict, **not** healthy-service system
acceptance (0/3 survive this additional audit). The separate center regression
also shows this crash. Its causal contribution to positive Y timeout is not
proven. Fixing the scoring service and its fail-closed reporting is the next
priority; this known defect prevents stable promotion.

## Retained Files

- `three_scenarios/`: original results JSONL, summary, CSV/MD/SVG, config,
  source manifest, three frozen worlds, and all three path-scrubbed trial logs.
- `center_v2/`: separate corrected center regression, never pooled.
- `mtc_*`: result, config, model inputs, 13-file source manifest, raw planning
  log and frozen world for each challenge family.
- `negative_control/`: real MoveIt readback, finger collision probe, source
  manifest, launch log and byte-identical input world.
- `physical_regression/`: separate default-scene RGB-D physical report, source
  and config sidecars, chart, CSV and path-scrubbed trial log.
- `installed_graph/`, `runtime_test_result.log`, `software_validation.json`:
  installed synthetic wiring and runtime software evidence, not physics.
- `cohort_summary.json`: explicit counts, boundaries and remaining gates.

All 531 recorded file bindings across these source manifests were verified
against Git blobs at the runtime commit. Shared-model and world fingerprints
are retained, not replaced by packaging hashes. Machine paths are scrubbed in
text captures; SDF input bytes and semantic JSON payloads are unchanged.
Earlier `baseline/` and `center/` attempts remain local under
`artifacts/runs/m2_virtual_gripper_20260927/`; their different source boundaries
are not relabelled as current-source evidence or pooled into these counts.

## Boundary

Both frameworks now expose seven arm joints plus two fingers at home, with
0.024 m initial fingers and 0.035 m opening. Python retains hand values through
arm trajectories and plans return-home from the actual virtual retreat state.
Its opt-in hand sweep uses whole-robot collision checking, at most 1 mm finger
steps and a five-second total stage deadline; it never commands controllers.
Late responses cannot commit a failed/timed-out virtual hand state.

Python closes to 0.022 m and releases to 0.028 m; MTC closes to 0.024 m.
TCP/candidates, object lifecycle/touch policy, settings, budgets and acceptance
remain different. Independent default physical regression does not prove
exact-scene physics. M2 remains open; no remote publication is implied.

Protocol and reproduction: [virtual joint state](../../../docs/virtual_joint_state.md).
