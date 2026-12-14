[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# Shared Hand Development Checks

Three separate checks on 2026-10-03. These are not a paired reliability cohort,
framework ranking, or stable-release acceptance.

| Attempt | Source | Outcome | Evidence |
| --- | --- | --- | --- |
| Native MTC | `706df8f` | PASS | 100.616 mm lift; 1.104 mm placement error; measured home; 17 clean exits |
| Python initial | `706df8f` | FAIL | Persistent left-finger contact after release; four actual hand commands |
| Python placement correction | `ef2745d` | FAIL | Final descent fraction 0.500, below 0.980; two hand commands, no release/home completion |

All selected `shared_palm_v1_pitch-20_yaw00`. Native commands reached nominal
35/24/35 mm per finger. The initial Python run retained its release retry.
The corrected Python run has incomplete open/close/release ordering, explicitly
reported as an error, not a passing hand sequence.

The native capture includes 550 physical trace samples, controller commands,
model/world inputs, final joints, shutdown acknowledgements and identical local
pre/post Release profiles. This is not clean-install reproduction. Python
captures retain independent physical/perception validator logs and sent hand
commands; strict shutdown and an independent return-home audit are not proven.

The correction removes a duplicate 39.332 mm palm offset: execution and
lookahead now use the literal object placement center `[0.45, -0.08, 0.041]`.
Measured compensation changed from 39.913 mm to 0.216 mm in these separate
attempts. This confirms coordinate semantics, not a reliability improvement.
Neither failure was reclassified; collision, tactile, trajectory-fraction and
placement thresholds were not relaxed.

Native stage-local payload/table permissions differ from Python's current
policy. The cause of the rejected descent is still unmeasured: collect actual
collision pairs before changing permissions. Starts, sensor snapshots, budgets,
IK, retiming, recovery and complete-task criteria remain unmatched. Do not pool
these outcomes or attribute differences to the framework.

RGB-D supplies a center with an upright prior, not visually measured full 6D
orientation. Gazebo truth is used for independent validation and Python payload
calibration. These are simulation results, not hardware or industrial safety
acceptance.

Reverify the normalized capture and its 525 Git source bindings:

```bash
python3 scripts/archive_shared_hand_checks.py \
  --captures artifacts/baselines/shared_hand_checks_20261003/capture
```

See the [shared policy](../../../docs/shared_hand_goals.md) and the
[open v1.1.0 gates](../../../docs/releases/v1.1.0-acceptance.md).
