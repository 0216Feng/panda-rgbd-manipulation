[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# MTC Repeats and Shutdown Evidence

Development evidence only, not formal v1.1.0 acceptance or a controlled
Python/MTC comparison. Different source cohorts are kept separate.

| Cohort | Source | Physical result | Shutdown result |
| --- | --- | --- | --- |
| Frozen three-repeat protocol | `5f67079` | 3/3 successful lift, upright placement, measured home | Not required; shutdown errors retained |
| Post-fix strict smoke | `a55f05a` | 1/1 physical success | 0/1 clean shutdown; overall smoke FAILED |

Pre-fix lift was 0.10069-0.10077 m, placement error 0.00161-0.00415 m, and
elapsed time 55.28-56.26 s. These are unchanged-configuration development
repeats, not independent formal acceptance coverage.

The post-fix run measured lift 0.10065 m, placement error 0.00578 m, tilt
0.000027 degrees, and physical evaluation time 56.98 s. All ten controller
motions completed, including measured return home. Fifteen of seventeen
launch processes exited cleanly. `move_group` and Gazebo exceeded launch's
SIGINT grace and were terminated by SIGTERM. The strict smoke remained FAILED
despite physical success. Do not pool it with physical-only results or claim
service-health acceptance.

## Evidence

- `pre_fix_protocol.json` was frozen before the three pre-fix runs.
- `summary.json` separates physical outcome, strict outcome, and source.
- `source_bindings.json` records 537 checked SHA-256 bindings to exact Git blobs.
- Attempts retain source/config/model inputs, result, physical trace, world,
  cleanup, and sanitized launch output. Post-fix shutdown node sets and error
  markers are retained separately.
- Software XML retains 694 pytest cases and 33 gtest cases. Colcon reports
  731 checks including four CTest wrappers, with zero failures/errors/skips.

The simulation-only adapter is not `Task.execute()`. The known upright box
and simulation-calibrated visual-center policy are unchanged. Native service
shutdown, controlled comparison, broader formal physical cohorts, algorithm
contribution, and clean-environment reproduction remain open. See the
[acceptance gates](../../../docs/releases/v1.1.0-acceptance.md).
