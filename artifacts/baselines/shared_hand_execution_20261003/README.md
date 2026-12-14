[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![Simplified Chinese](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# Shared Physical Hand Execution

Five separate development attempts, 2026-10-03. No pooled success rate,
paired framework comparison, hardware validation or stable acceptance claim.
All five normalized captures re-verify 971 Git file bindings. Their original
hash-bound hand verifiers are replayed, so a later bug fix cannot turn an
earlier failed wrapper into a passing historical result.

| Attempt | Source | Complete gate | Independent physical result | Strict shutdown |
| --- | --- | --- | --- | --- |
| Python initial | `e13c267` | FAIL: snapshot admission | FAIL; no hand command sent | PASS, 23/23 exits |
| Native initial | `e13c267` | FAIL: status mapping and forced server shutdown | PASS; lift 100.776 mm, place error 1.139 mm | FAIL |
| Python bounded admission | `9b6e77e` | FAIL: all snapshots rejected for 10 s | FAIL; no hand command sent | PASS, 23/23 exits |
| Native bounded admission | `9b6e77e` | PASS | Lift 100.478 mm, place error 0.292 mm | PASS, 17/17 exits |
| Python simulation clock | `245a615` | PASS | Lift 119.527 mm, place error 0.090 mm | PASS, 23/23 exits |

The initial native task and physics actually succeeded, but its wrapper
expected action status 1 rather than installed `ResultCode::SUCCEEDED == 4`.
Gazebo also needed forced termination. That complete gate remains failed.
Python compared simulation-stamped joints against system time; the opt-in
launch now selects simulation time and startup rejects a wrong clock domain.

The passing commands use the same physical dual-finger waveform, measured
start at 0.1 s and target at 2.1 s, explicit unchanged path/goal tolerances,
4 s goal-time allowance, strict success/code zero and measured endpoints.
No effort override, action-error promotion or hand-goal retry is allowed.
Whole-robot sampled hand audits retain the measured arm pose without changing
contact permissions. Python checks 6/13/12 samples and native checks 7/13/11;
different actual starts explain sample counts and are not matched task starts.

Passing Python evidence includes 67/67 attachment reads, 11 independent home
samples over 1.083 s and clean cooperative shutdown. Native has 10 independent
home samples over 1.002 s, 518 physical trace samples and unchanged captured
Release build profiles. These are separate observations, not comparative
performance measurements or continuous collision/zero-velocity proof.

## Reverification

```bash
python3 scripts/archive_hand_execution_checks.py \
  --capture artifacts/baselines/shared_hand_execution_20261003/capture/shared_hand_execution_python_20261003 \
  --capture artifacts/baselines/shared_hand_execution_20261003/capture/shared_hand_execution_native_20261003 \
  --capture artifacts/baselines/shared_hand_execution_20261003/capture/shared_hand_execution_python_admission_20261003 \
  --capture artifacts/baselines/shared_hand_execution_20261003/capture/shared_hand_execution_native_admission_20261003 \
  --capture artifacts/baselines/shared_hand_execution_20261003/capture/shared_hand_execution_python_simclock_20261003
```

[Software evidence](software_validation.json): 1,707 Python cases, 94 Google
Test cases and 9 CTest wrappers, zero failures/skips. This is 1,810 checks,
1,801 distinct cases; native C++ source is unchanged by the Python clock repair.
Logs are formatting-normalized only. See [protocol](../../../docs/shared_hand_execution.md)
and [formal gates](../../../docs/releases/v1.1.0-acceptance.md).

Next: match contact phase permissions and task snapshots, verify cancellation
acknowledgement/terminal behavior, then freeze shared start/IK/time/retiming/
recovery/full criteria before formal paired and fault cohorts. Stable remains open.
