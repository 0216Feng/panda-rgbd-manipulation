[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# Independent Python Home and Shutdown

One predeclared fresh-world RGB-D Python development smoke, 2026-10-03, source
`a6b712cdbc5076ca9702e2dce444d7c7d1e85a2f`. Physical, attachment, home and strict
shutdown checks all pass, independently retained. Not a formal reliability cohort
or a controlled framework comparison. Earlier CLI failures/smokes are unchanged.

| Evidence | Result |
| --- | --- |
| Independent physical lift | 0.1189382092 m |
| Final placement error | 0.0054818611 m |
| Final tilt | 0.0000443962 degrees |
| Trial measurement time | 127.1422 s |
| Attachment scene reads | 66/66 match; lift and descent covered |
| Post-terminal joint feedback | 10 complete samples in 1.015559 s |
| Final feedback receipt age | 0.090157 s |
| Maximum home error in last three samples | 0.00819268 rad; limit 0.03 rad |
| Started/cleanly exited processes | 23/23 |
| Shutdown signals | One SIGINT to launch parent; no escalation |
| Gazebo cooperative Stop | Acknowledged, clean server exit observed |
| Owned process group / log drain | No live remainder / complete |
| Verified source bindings | 190 |

Home feedback is collected only after the physical pipeline terminal message,
with advancing header stamps; the initial home state is not substituted. Missing,
stale, invalid or incomplete feedback fails. The full launch pipe remains captured
through shutdown; child tracebacks, missing exits, forced signals and missing Stop
acknowledgement cannot be hidden by physical success. Retained sidecars are
checked against the stored result and complete exit log during archive verification.

This opt-in run uses native Gazebo and the existing MoveIt lifecycle entry point,
unlike earlier Python CLI captures. Numeric home/freshness gates match the native
collector, but Python also requires three post-terminal samples; full criteria,
controller dynamics, contact policies, starts, perception and budgets are not yet
matched. No cohorts are pooled or frameworks ranked. Sampling does not prove
continuous-path collision freedom or zero final velocity. RGB-D retains an upright
prior, and Gazebo truth participates in calibration/validation. Stable physical,
safety and clean-environment gates remain open.

Evidence: [manifest](archive_manifest.json), [source bindings](source_bindings.json),
[software validation](software_validation.json),
result,
cleanup,
shutdown health,
[protocol](../../../docs/python_home_shutdown.md).
