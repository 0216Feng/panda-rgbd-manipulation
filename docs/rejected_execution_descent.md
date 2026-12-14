[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](rejected_execution_descent.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](rejected_execution_descent.zh-CN.md)

# Rejected Execution Descent Diagnosis

Development protocol, 2026-10-03. The corrected shared-placement Python smoke
failed at actual descent stage 6 with fraction 0.500 below 0.980. Existing
`diagnose_rejected_descent` probes only nominal pre-place lookahead, not this
actual rejection. Do not infer the collision pair from that earlier probe.

`diagnose_execution_descent:=true` is a separate, default-off observation:

- Only after Cartesian retries and recovery choices are exhausted at a placement
  descent rejection, collect one diagnostic before reporting the original failure.
- Freeze all nine raw measured arm/finger positions, requiring feedback receipt
  within 0.5 s wall time; do not clamp joint values or substitute home or a
  different finger aperture. Read attachments, world geometry, transforms,
  padding/scaling and the allowed collision matrix from the live scene.
- Compute one endpoint IK from that seed with collision checking disabled **for
  observation only**. Check the resulting arm positions, original measured
  fingers and captured attachments against full-robot state validity.
- Use at most three services with 2 s wall-clock response limits and a 1 s IK
  budget. Missing services, malformed inputs, absent IK and timeouts remain
  diagnostic failures; late responses cannot complete the probe twice.
- Never execute the IK, publish a scene modification, alter an ACM entry or
  replace the original task failure with success. Reports are embedded in the
  terminal task result and logged for source-bound captures.

An endpoint contact proves only that this seeded IK endpoint is invalid under
the live scene. It does **not** prove the cause of every rejected intermediate
sample. Scene reads are not transactionally locked across services. A valid
endpoint does not make the Cartesian path valid. This probe is not safety or
stable-release acceptance.

Predeclared next check: commit/build the source, then one fresh default-world
Python RGB-D smoke with the existing shared candidate and 35/24/35 mm hand
goals. Retain the original task outcome and any diagnostic result:

```bash
python3 scripts/run_shared_hand_python_smoke.py --diagnose-execution-descent \
  --output-dir artifacts/runs/shared_hand_python_descent_diagnostic_20261003
```

No collision, contact, physical, fraction or quality threshold changes are part
of this protocol. Decide whether a phase-local contact policy is appropriate
only after examining actual scene/attachment/ACM/contact evidence. The
[shared-hand checks](shared_hand_goals.md) and
[v1.1.0 gates](releases/v1.1.0-acceptance.md) remain separate.

The frozen `7332df4` check failed with fraction 0.750. Its endpoint reported
table/payload penetration of 4.915 mm and a vertical attachment rotation despite
selection of a -20-degree candidate. The proposal callback overwrote execution
geometry, and calibration was not republished. Both defects are repaired without
changing the ACM. The [failed source-bound observation](../artifacts/baselines/execution_descent_diagnostic_20261003/README.md)
remains separate. Predeclared repair check: one new-source fresh-world smoke
with the same options and a new output directory ending `_authority_fix_20261003`.
Retain any failure; do not pool outcomes or declare the release gates passed.

That separate `e82ed8e` repair check passed independent physical validation:
0.119311 m lift and 0.005060 m placement error. The original failed observation
is unchanged. The [repair capture](../artifacts/baselines/candidate_attachment_repair_20261003/README.md)
is one development smoke, not a reliability cohort. Successful-stage live
attachment readback, independent Python home measurement and strict shutdown
verification remain open.
