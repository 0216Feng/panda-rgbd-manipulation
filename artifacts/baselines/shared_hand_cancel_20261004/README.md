[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Owned Hand Cancellation Development Evidence

Three separate cancellation attempts, each bound to its own source commit.
All three task and physical-trial outcomes remain **FAILED** as required by
the injected fault. Only the final cancellation probe passes; earlier failures
are not reclassified or pooled into a reliability rate.

| Attempt / source | Cancellation probe | Preserved reason |
| --- | --- | --- |
| Initial / `5c7287b` | FAILED | Generated NumPy UUID bytes rejected by the first verifier |
| UUID repair / `94c16bd` | FAILED | Fixed wall delay did not demonstrate enough physical finger motion |
| Measured trigger / `b63e084` | SUCCESS | Expected task failure; owned cancellation and independent stationarity verified |

The final trigger observes 0.5180 / 0.5179 mm dual-finger displacement before
requesting cancellation. The owned UUID acknowledgement takes 0.883 ms and
the canceled terminal follows 49.025 ms later. The independent post-terminal
window contains 10 advancing samples over 1.0585 s; the original velocity,
displacement, freshness and physical-motion gates pass. Each launch exits
cleanly (22/22 processes). These observations do not certify continuous safety
or hardware stopping behavior.

The **separate normal pick regression** in [positive/archive_manifest.json](positive/archive_manifest.json)
passes the complete gate: 119.192 mm lift, 5.873 mm placement error, upright
placement, three strict hand goals, 64 successful attachment readbacks, 10
post-terminal home samples, and 23/23 clean process exits. This is one
development smoke, not formal reliability or a Python/MTC comparison.

Cancellation source bindings: **599**. Normal-pick source bindings: **200**.
Frozen own-Git verifiers recompute the historical outcomes from raw logs and
sidecars. Machine roots are redacted; measurements and failures are unchanged.

```bash
python3 scripts/archive_hand_cancel_checks.py \
  --capture artifacts/baselines/shared_hand_cancel_20261004/capture/shared_hand_cancel_20261004 \
  --capture artifacts/baselines/shared_hand_cancel_20261004/capture/shared_hand_cancel_uuid_20261004 \
  --capture artifacts/baselines/shared_hand_cancel_20261004/capture/shared_hand_cancel_motion_20261004
python3 scripts/archive_hand_execution_checks.py \
  --capture artifacts/baselines/shared_hand_cancel_20261004/positive/capture/shared_hand_cancel_positive_20261004
```

Software: 1,782 Python cases, 94 Google Test cases and nine CTest wrappers pass,
with no skips/failures (1,885 checks / 1,876 distinct cases). C++ sources are
unchanged from rc.17; CTest reruns the existing Release build.
See [software_validation.json](software_validation.json),
[protocol](../../../docs/shared_hand_cancellation.md) and
[stable gates](../../../docs/releases/v1.1.0-acceptance.md).

Native UUID cancellation parity, representative timeout/denial/late-acceptance
fault cohorts, contact/attachment ownership, matched snapshots and task
settings, controlled full-task comparison, formal physical cohorts and clean
Ubuntu reproduction remain open. No upload or stable promotion is asserted.
