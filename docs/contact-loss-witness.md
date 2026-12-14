[English](contact-loss-witness.md) | [简体中文](contact-loss-witness.zh-CN.md)

# Post-plan contact refusal

The native task samples a stationary payload after planning and before applying its loaded suffix. A healthy latest contact message does not prove uninterrupted contact. If the hold refuses a contact change, `native_result.postplan_hold_record.refusal_contact_frame` records the **most recent disqualifying callback bound to the rejected sample**, not the last poll or necessarily the first loss. It records the receive clock, source stamp, callback sequence, both raw collision names for each pair, total pair count and decoded finger/foreign-contact flags. Empty pairs mean that callback reported no contacts; they do not prove the object fell.

Pair evidence is bounded to 32 pairs and 256 bytes per name; incomplete evidence cannot substantiate a loss classification. A later healthy callback cannot erase the recorded loss. The diagnostic does not command joints or change acceptance, deadlines or handling of failure. Historical captures without the field remain historical; a fresh collector requires schema 1 when a hold is recorded.

From the clean candidate workspace in sourced WSL, after building the current native worker:

```bash
python3 scripts/diagnostics/run_contact_loss_witness.py
python3 scripts/diagnostics/run_contact_loss_witness.py --execute
```

This registers one fresh negative-Y RGB-D input and one native task at the previously failing layout. The distinct private directory under `artifacts/runs` binds the commit, binary hash, exact commands and owned child exits. Do not overwrite or promote a diagnostic; a run with no refusal does not establish a repair or count towards qualification. If no hold was reached, the question was not tested.

For the paired Python failure diagnostics, pass `--case center-velocity` or `--case positive-clock` to **both** commands. Each gets a fresh input and one physical attempt. In the former inspect `arm_timing_events` for transfer 2; in the latter inspect `outside_handoffs` for descent 5. A refusal records `now_ns - stamp_ns = age_ns` from a single clock read. A moving joint also records its name, signed velocity, unit and unchanged limit (0.02 rad/s for the arm or 0.002 m/s for a finger). An accepted guard, a refusal with replayable measurements and a task that never reached the guard are different outcomes. Raw data stays local.
## Passive settling comparison

Add `--case center-velocity --observe-settling` to both the declaration and execution command for a separate private observation. No timer or retry is added to arm control. The independent telemetry subscriber keeps native-rate joint and contact callbacks and exports the 150 ms wall-time window with bounding samples. The primary anchor is a matched, refused finger sample after transfer 1. An uninterrupted motion trial may instead provide a secondary moving sample between transfer 1 completion and transfer 2 dispatch. No eligible window is an inconclusive result.

Two fresh stationary joint observations spanning at least 10 ms of joint-header time are required; a subsequent out-of-bounds observation resets that interval. Complete gap-bounded contact observations must name both pad/target pairs only. Missing sequence or publisher identity is **sampled only**; absent bounding frames or a sequence/time discontinuity are **insufficient**. These scores are read-only simulation evidence, not permission to dispatch or proof against sub-sample physical slip.

**Measured outcome.** Both diagnostic picks and measured returns home passed; neither reproduced the moving-start refusal. The first observer invalidated the whole capture. The second retained bad-packet times and cap boundaries by stream. In a 396.82 ms command-free interval, the maximum observed finger speed was 0.107 mm/s (limit 2 mm/s). Its 150 ms reference contained 29 joint and 115 bilateral contact samples, with advancing sequence numbers but no per-message publisher identity. This is a nominal reference, **not** a recovery time. No new formal slots; the previous failure remains.

**Decision.** Do not retry motion or tune damping from this evidence. The configured 250 Hz loop drives 15 g fingers. In the nominal linear free-axis model with sampled PD and held force, the configured derivative gain gives pole radius 0.711. Substituting the continuous critical-damping gain gives 1.252 (unstable in that model). Neither number is a measured pole while gripping. Stop identical batches; use a separately registered, simulation-only controlled disturbance to test whether speed, pose and bilateral contact recover before considering any dispatch change. Local replay: `python3 scripts/diagnostics/replay_passive_pair.py`.
## Controlled hand-axis pulse

For native DDS provenance, add `--native-receipts` to both hand-pulse commands after building the C++ package. A read-only subscriber keeps up to 250 ms before the first pulse event and 2 s after it. Each record contains original serialized ROS bytes, publisher GID, publication sequence and timestamps. Incomplete captures and ambiguous publishers cannot certify the window. The witness sends no commands and proves no physical behavior between samples.

The first native receipt replay verified single publishers and advancing sequences. Two consecutive joint messages were 4 ms apart by header but 50.443 ms apart by receipt, above the unchanged 50 ms ceiling. The later descent-4 handoff refused its initial read in 1.45 ms, before any scene request or stage-4 action. Do not equate that later task refusal with a dropped message in the pulse window.

An optional `--fresh-entry` diagnostic can be added only to native-receipt pulse trials. For a first stationary but age-expired read, before any scene RPC, it discards that measurement and checks at most one newer replacement against drift, ownership, the original deadline and the actual scene. Grossly stale, future, malformed or moving input is not admitted this way. Even a match **retains the refusal and sends no trajectory**: this is a prospective test of joint/scene reacquisition, not proof of continuous payload contact or safe restart. With the option off, normal task behavior is unchanged.

Measured pulse response and evidence gaps

Declare one private diagnostic with `python3 scripts/diagnostics/run_contact_loss_witness.py --case center-velocity --hand-pulse`; repeat that command with `--execute` to run it. This uses the existing simulated hand +Y 0.25 N / 50 ms pulse at payload settling, **not** during transfer 2. Score wall time from the logged clear event, not the application or final task verdict. Verify the injection against the original log and the arm and gripper action intervals before interpreting raw joint, contact and object-pose samples. Report observed excursion, last speed exceedance, sustained sampled settling, and translation/rotation relative to the pre-pulse pose separately. An issued force is not a measured wrench, and observations never authorize motion or enter formal counts.
