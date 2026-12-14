[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](python_home_shutdown.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](python_home_shutdown.zh-CN.md)

# Python Home and Shutdown Evidence

Predeclared development protocol, 2026-10-03. Default benchmark behavior remains
unchanged. Two opt-in checks supplement, rather than replace, physical validation
and successful-stage attachment readback.

`observe_home_feedback:=true` starts an independent read-only node. It ignores
pre-terminal joint feedback and observes one wall-clock second after the physical
pipeline's terminal result; completion later than two seconds fails. Require at
least three complete finite arm/finger samples spanning 0.2 s, advancing joint
header stamps, latest receipt age at most 0.5 s, and the last three arm samples
within 0.03 rad of the same seven-joint home target used by the native collector.
No initial/home substitute or execution command is sent. Missing, stale, invalid,
nonphysical or failed-task evidence fails closed. This does not prove joint
velocity settling or independently validate every motion endpoint.

`--require-clean-shutdown` uses the established native Gazebo server and isolated
MoveIt lifecycle entry point, without changing controllers or planning gates.
It retains the complete launch pipe during cooperative `/server_control` Stop
and parent-only SIGINT, then checks every started child has a clean exit, launch
return code zero, no remaining owned process group or error markers, an
unambiguous `data: true` Stop acknowledgement, and complete log drain. Escalation,
missing evidence and stream failures remain failures. Source fingerprints include
the reused native shutdown helpers. Legacy CLI captures are not reclassified.

After committing and rebuilding, run one fresh default-world RGB-D check with
the existing shared candidate, hand goals and untouched safety/quality gates:

```bash
python3 scripts/run_shared_hand_python_smoke.py --diagnose-execution-descent \
  --observe-attachment-readback --observe-home-feedback --require-clean-shutdown \
  --output-dir artifacts/runs/shared_hand_python_home_shutdown_20261003
```

Keep physical, attachment, measured-home and shutdown outcomes separate, including
all failures. This changes the opt-in server/lifecycle backend relative to prior
Python smokes, so it is not a pooled reliability cohort or a controlled Python/MTC
comparison. Remaining common-input, dynamics/contact-policy/budget and formal
physical/safety/clean-environment gates stay open. Completion of a stable release,
not a smoke or RC, triggers the next stable acceptance plan.

The frozen `a6b712c` check passed all four observations: 0.118938 m lift,
0.005482 m placement error, 66 matching attachment reads, 10 post-terminal joint
samples and 23/23 clean process exits. No forced shutdown was used. See the
[separate source-bound archive](../artifacts/baselines/python_home_shutdown_20261003/README.md).
This closes the single-smoke collection prerequisite, not the formal gates.

## Native Sampling Parity

Predeclared next development check, 2026-10-03. The native execution runner can
opt in with `--observe-home-feedback`. It reuses the exact `HomeFeedback` engine
and archive contract above, ignores pre-terminal feedback and freezes the window
before waiting for a potentially later physical-validator result. Only a native
terminal with both execution requested and performed counts as physical input.
`home_feedback.json` preserves raw samples and must equal the result sidecar.
Legacy captures keep their original single-sample scope; they are not promoted.

```bash
python3 scripts/run_mtc_gazebo_smoke.py \
  --native-services --require-clean-shutdown --observe-home-feedback \
  --grasp-candidate-policy shared_palm_v1 \
  --gripper-command-policy shared_hand_goals_v1 \
  --output-dir artifacts/runs/shared_hand_native_home_20261003
```

Commit source and rebuild before this fresh-world check. This protocol is not a
passing result. Matching the home collection gate does not match controller
dynamics, contact policies or the other full-task inputs. Do not pool it with
the earlier Python smoke or infer framework reliability or timing rankings.

The frozen `25e8177` native check passes physical validation, ten post-terminal
samples over 1.002120 s and 17/17 clean exits. The normalized
native window archive
re-verifies 191 source bindings. This confirms one shared collection gate,
not a paired experiment or formal acceptance.
