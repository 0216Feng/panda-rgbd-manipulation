[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# MTC Controller-Adapter Development Evidence

One complete ten-motion physical smoke passed at source `08ec770`. This is
**1/1 at the final development settings**, not a reliability cohort or formal
v1.1.0 acceptance. Three earlier failed attempts at different source/settings
are retained separately; do not pool the iterations into an algorithm rate.

| Attempt | Source | Outcome | Boundary |
| --- | --- | --- | --- |
| 01 | `9aa3345` | Failed | Action server became visible before hand activation; hand feedback did not match the next-stage start. |
| 02 | `afbb67e` | Failed | Active-controller and measured-endpoint checks passed for open/pre-grasp; approach rejected for nonzero terminal velocity. |
| 03 | `dc7ca93` | Failed | TOTG geometry re-audit passed, but an exact-zero terminal-velocity check rejected floating-point residue before sending the arm command. |
| 04 | `08ec770` | Passed | Bounded numeric correction, all ten motions, physical lift/upright placement, and measured return home. |

Final-attempt independent measurements:

- Lift: **0.10068 m**; minimum 0.05 m.
- Placement error: **0.00533 m**; maximum 0.05 m.
- Final tilt: **0.000095 degrees**; maximum 15 degrees.
- Native execution time: **33.72 s**; whole smoke before cleanup: **55.75 s**.
- Seven retimed arm stages audited at **1,830 samples**, in addition to the
  original complete-task audit. All ten controller commands and measured
  endpoints, including three dual-finger motions, are in `result.json`.
- Final software regression: **714 checks, zero failures**. The earlier invalid
  quaternion test fixture failure is preserved, not deleted or relaxed.

`source_bindings.json` verifies **536 file bindings** across four source
manifests against their exact Git blobs. Each directory contains the frozen
world, effective-model manifest, runtime versions, native/independent results,
physical trace, sanitized launch output, and cleanup signals.

## Scope And Limitations

MTC generates the task, but execution uses a MoveIt arm / dual-finger controller
adapter, not `Task.execute()` or `execute_task_solution`. Attachment changes
only update MoveIt collision ownership; no Gazebo attachment/teleport is used.
Online target center comes from RGB-D with existing simulation-calibrated
offsets and an explicit known-upright-box prior. Gazebo truth evaluates physics.
This does not demonstrate arbitrary-object 6D vision or real hardware.

Controller timing, candidate policy, initial state, and perception must still
be aligned before attributing Python/MTC differences to a framework. Retain a
predeclared repeated/fault cohort before any physical-reliability claim.
Shutdown emits interrupt-related errors in several native/Python processes;
owned-process cleanup is verified, **graceful whole-system health is not**.

See the bilingual [execution contract and reproduction command](../../../docs/mtc_execution.md)
and the unchanged [formal v1.1.0 gates](../../../docs/releases/v1.1.0-acceptance.md).
