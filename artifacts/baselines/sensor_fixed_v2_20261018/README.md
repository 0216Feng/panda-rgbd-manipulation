[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](README.zh-CN.md)

# Frozen Sensor-Input Physical Regression v2

Source `475bda5a5a74ddec8568cfa2901845988ac5b3a0`. All twenty predeclared fixed
positions finished without replacements, skipped positions, source/runtime
changes or relaxed limits. Each backend passes this source-bound fixed gate,
**not** complete v1.1.0/M2 or final-release acceptance.

| Backend | Planned / Recorded | Successes | Unrun | Fixed Gate | Wilson 95% |
| --- | ---: | ---: | ---: | --- | --- |
| Native controller adapter | 10 / 10 | 10 | 0 | PASS | 72.2-100% |
| Python | 10 / 10 | 10 | 0 | PASS | 72.2-100% |

Two successful same-source qualification captures precede the cohort and are
excluded from its denominator. Plan-only, missing-qualification and old-source
qualification CLI checks return 0/2/2, each with twenty UNRUN and zero dispatch.
Historical successes do not qualify this source. See CLI proof.

Fixed outcomes and independent physical measurements

All twenty original verdicts, two qualification verdicts and their evidence-file
hashes agree with independent replay. No unexplained
controller failures, missing task terminals, runtime identity failures or
unverified Stop/owned cleanup were recorded. Actual owned SDK maps identify
the explicit project sensor with TracerPid zero. This is one loop observation,
not a motion interlock or continuous debugger monitor.

| Independent Measurement, Valid n=10 Each | Native | Python |
| --- | ---: | ---: |
| Mean lift delta | 120.226 mm | 119.036 mm |
| Minimum lift delta | 120.213 mm | 117.859 mm |
| Mean final 3D placement error | 0.200 mm | 2.539 mm |
| Maximum final 3D placement error | 0.386 mm | 16.315 mm |
| Maximum final tilt | 0.000124 deg | 0.000097 deg |
| Mean reported capture time | 100.172 s | 136.994 s |

These are simulation observations, not hardware precision or framework ranking.
Search/IK/stage/transaction/recovery policies still differ. Native execution
uses the existing MoveIt arm/dual-finger adapter, not MTC `Task.execute()`.
Capture time is not just planning time or whole-experiment wall time. No pooled
framework confidence interval is claimed.

The [v2 protocol](../../../docs/regression_cohorts_v2.json) retains v1 counts,
limits, seed and order while binding a new visual source/world/sensor. Every
capture uses snapshot b37302d2... and world 9062d121.... Input is a frozen visual
center with a known upright prior, not fresh detection replay or visual 6D
orientation. Original v1 inputs, failed cohorts and verdicts stay unchanged.

Gates retain lift >=50 mm, 3D placement error <=50 mm, tilt <=15 degrees, the
original measured-home window, 40 s cumulative computation and 240 s outer
deadline. Every actual arm command requires finite phase-world distance
evidence. Effective phase ACMs and different native/Python sampling rules apply;
this is not self-collision, unmasked clearance, continuous physical collision
proof or hardware safety.

## Evidence

- Journal, CSV,
  machine summary, original report.
- Frozen plan, runtime identity,
  qualification, orchestrator terminal.
- Source bindings, software record,
  figure inputs and rendering correction.

Python **3514 tests pass** on the captured source. The repeated final 134-case
focused check is not added. The initial missing-file command ran no tests;
it and the 130-case precursor remain separately retained. No unchanged C++ suite
is newly run or counted. The first plot failed on subtractive floating-point
error at the 100% CI boundary; the final renderer draws unchanged endpoints.

Post-packaging checks retain 65 passing focused cases
on the documentation/evidence worktree, separately from the 3514 source-qualified
tests and all physical denominators.

372 original text files retain original/normalized/archive SHA-256 identities in
the index. Repository/home/host paths and line endings
are normalized; logs and large text files use deterministic gzip. Archived world
bytes therefore differ from the original derived-world hash; both are recorded.
Raw originals remain local. The seal covers every
packaged file except itself.

## Next Gate

Implement and qualify changed-world input acquisition and execution adapters,
then run the original seeded-random 30-per-backend / 9-per-stratum design.
Every changed world needs its own action-free RGB-D source before paired
execution, never a truth pose substituted as planner input. Obstacle families,
moving-arm cancel, OMPL contribution/ablation, clean reproduction and fresh
final-release-commit acceptance remain OPEN. Recording this checkpoint performs
no release, tag or upload.
