[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Native Lifecycle Development Evidence

Development-only, headless opt-in evidence. This is not stable v1.1.0 acceptance,
a Python/MTC controlled comparison, real hardware or `Task.execute()`.

## Frozen Confirmations

Source `05f8b81d1c327dfbe53139cccc6db53749e1028f`. The protocol declares three
fresh-world trials before the first one, with no failed-trial replacement:
180 s task timeout, lift >= 50 mm, placement error <= 50 mm, tilt <= 15 degrees,
fresh physical/joint feedback, measured return home, every launch process
cleanly terminated, no crash/stack/unload/escalation marker and acknowledged
cooperative Gazebo stop. The model, world and planning budgets are unchanged.

| Confirmation | Physical | Strict shutdown | Clean processes | Lift (mm) | Placement error (mm) | Task time (s) |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | pass | pass | 17/17 | 100.737 | 4.879 | 57.076 |
| 2 | pass | pass | 17/17 | 100.746 | 2.197 | 53.129 |
| 3 | pass | pass | 17/17 | 100.780 | 20.707 | 55.047 |

Each trial executes ten ordered motions through simulation controllers, verifies
seven retimed arm stages and dual-finger commands, and independently measures
lift, upright placement and home. This small 3/3 cohort does not establish
general reliability, exact-obstacle performance or a formal release threshold.
Task time excludes pre-launch provenance preparation and shutdown.

## Retained Development Attempts

Ten exploratory attempts are separate from the confirmations. Nine fail strict
health, including one task timeout after lift; the final exploratory smoke
passes physical checks and all 17 clean exits. Do not pool these sources with
the confirmation cohort or erase the failed attempt after a later pass.

| Attempt | Physical | Strict result | Scope |
| --- | --- | --- | --- |
| diagnostic_01 | pass | fail | stock MoveGroup, GDB executor crash |
| native_01 | pass | fail | first native entry points |
| native_debug_01 | pass | fail | controller-node callback-group crash |
| native_02 | pass | fail | cooperative Gazebo stop fixed; MoveGroup still crashed |
| native_debug_02 | pass | fail | main-node callback-group crash |
| native_03 | fail | fail | task timeout after lift; no terminal task evidence |
| native_debug_03 | pass | fail | extended main-node stack |
| native_04 | pass | fail | adapter guards; additional capability still unloaded |
| native_debug_04 | pass | fail | registers and loader mappings identify Pilz sequence library |
| native_05 | pass | pass | guard every enabled capability through original selection loop |

Each directory retains its exact source manifest, configuration/dependency
versions, effective model sidecar, native result, independent physical trace,
world, cleanup report, strict health verdict and sanitized launch output.
The diagnosis does not suppress signals, leak libraries or call `_Exit`.
Original CLI/GUI paths remain unchanged and are not certified by this evidence.

## Audit and Reproduction

- [Summary](summary.json): every attempt, source and health outcome.
- [Git bindings](source_bindings.json): each source file verified against its recorded commit.
- [Frozen protocol](confirmation_protocol.json): declared scope and thresholds.
- `confirmation_supervisor.py`: exact archived development supervisor; its original
  execution location is `artifacts/runs/mtc_native_repeat_20261001.py`, not this directory.
- `software_tests/`: final source passes 724 pytest cases, 33 gtest cases and
  four CTest wrapper checks: **761 checks**, no errors/failures/skips.
- [Lifecycle contract](../../../docs/native_service_lifecycle.md): opt-in commands,
  licensing, supported MoveIt version and diagnosis scope.

The independent evaluator uses Gazebo target pose only for outcome validation;
online MTC target center is RGB-D, with existing simulation-calibrated offsets
and a known upright-box prior. There is no Gazebo attachment/teleport shortcut.
Controlled framework comparison, clean-environment reproduction, broader
physical/safe-stop cohorts and custom planning contribution remain open in the
[formal acceptance plan](../../../docs/releases/v1.1.0-acceptance.md).
