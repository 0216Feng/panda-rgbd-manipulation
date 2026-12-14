[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](payload_settling.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](payload_settling.zh-CN.md)

# Held-Payload Settling Admission

Retained v4 failure boundary:
source 168559d retains three passes, two failures and one UNRUN. Python now starts
and admits settling but fails placement validation; positive-Y native refuses
finger feedback before admission. Its rejected speed was not retained. Future
label/value diagnostics are software improvements, not a physical repair.

First v3 integration evidence
retains one native physical pass, one Python constructor failure and four UNRUN.
Repair ac46708 passes 3874 Python cases and a real zero-action constructor smoke;
new complete physical qualification remains required. No failure is upgraded.

`shared_payload_settling_v1` is opt-in and action-free. Default `none` preserves
existing execution. It admits a held payload before full-pose calibration;
it does not replace the original model-update, collision or physical checks.

## Motivation

The retained failure archive and graph
separate the original qualification from this software-only candidate.

The second pose qualification on source 37c0a2f retains four passing tasks,
one native failure and one UNRUN. The positive-Y native suffix plan was audited,
but the subsequent calibration stability guard refused execution. A separate
steady-receipt trace shows about 2.14 degrees of rotation change and 0.35 mm of
translation during the roughly 0.71 s transaction. The exact rejected native
sample was not retained, so this is diagnostic evidence, not a metrology bound.
The original task remains FAILED. The earlier pre-measurement-window analysis
is retained locally as invalid and is not used to justify this policy.

## Bounded Contract

- Wait at least 1 s, accept no later than 2 s; no action, task rerun or budget reset.
- Require at least four distinct physical samples spanning at least 300 ms.
- Samples must be world-frame, finite, sequenced and received within 150 ms;
  sample gaps in the accepted window must not exceed 150 ms.
- Every recent pose must stay within 0.5 mm / 0.25 degrees of that window's
  first pose. Quaternion sign changes are not physical rotation.
- Require complete fresh stationary nine-joint held feedback. Relative joint
  movement is bounded by 1 mrad for the arm and 0.1 mm for each finger.
- Use original joint stamps; temporarily future stamps may wait for clock
  alignment within the existing freshness bound, never be rewritten.
- Cap retained observations at 128. Deadline, stale/moving data or capacity
  refusal cannot send a new controller goal or produce a successful admission.

The entire observation consumes the original 40 s computation allowance and
stays inside the original 240 s task deadline. It is not excluded as controller
execution time. After admission, newly acquired calibration poses/joints must
still match the final settling observation. The original calibration 20 mm /
30 degree envelope and post-plan/post-apply 2 mm / 1 degree guards are unchanged.

Python uses a steady-clock timer; native C++ polls on the existing task worker,
leaving ROS subscriptions available. Both record raw sample/feedback sequences
and the effective contract, including incomplete observations on failure.
Independent replay binds the decision to calibration and the original budget.
This is finite-sample stability evidence, not continuous-time contact or safety
certification. Pose input remains simulator-assisted, not unknown-orientation
visual 6D estimation.

## Execution Profile

Use the separate [settled v3 manifest](random_regression_settled_v3.json):

```bash
python3 scripts/run_random_regression.py --mode qualification --execute \
  --execution-profile full_pose_settled_v3 \
  --output-dir artifacts/runs/settled_qualification
```

This selects full-pose calibration plus `--payload-settling-policy
shared_payload_settling_v1` on both backends. Old manifests, denominators,
numeric limits and thresholds are not rebound. Fresh same-source qualification
and complete cohorts remain required. Implementation and unit checks alone do
not establish physical improvement or close v1.1.0 acceptance.
