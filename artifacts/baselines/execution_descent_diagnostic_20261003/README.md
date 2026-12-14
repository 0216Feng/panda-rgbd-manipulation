[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# Execution Descent Diagnostic

One predeclared default-world RGB-D development check from `7332df4`,
2026-10-03. **FAILED**, 106.482 s: stage 6 descent fraction 0.750 below 0.980.
Only open/close hand commands completed; no release/home completion or accepted
physical-success metrics. Strict shutdown remains unverified. Not a reliability
cohort, framework ranking, or formal v1.1.0 acceptance.

The new bounded observation captured a 4.26 ms-old raw nine-joint seed, the
live scene/attachment/ACM, one endpoint IK and full-robot state validity. The
endpoint was invalid: `table` / `target_cube`, penetration **4.914868 mm**.
No diagnostic IK was executed and no collision permission changed. Scene
reads are not transactionally locked; this is endpoint evidence, not a proof
of every rejected intermediate sample.

The selected candidate was `shared_palm_v1_pitch-20_yaw00`, but the attachment
contained the vertical candidate's rotation. At the requested hand goal, box
corner calculation gives minimum Z **-4.914884 mm** in `panda_link0` with that
observed rotation, versus **+1.223325 mm** with the selected nominal rotation.
Both centers are identical. The default table top is at base Z zero. This is a
requested-goal geometric check, not a reconstruction of the entire path or a
counterfactual physical-success claim.

Source inspection found the manager's streaming proposal callback overwrites
the explicitly selected execution candidate; grasp calibration also did not
republish its local payload transform. The subsequent repair prioritizes explicit
execution selections over proposals and publishes calibrated geometry. It does
not permit payload/table collisions. Keep this failed capture unchanged when
testing the repair in a separate fresh world.

177 Git source bindings verified; original-file hashes and normalization are
recorded in `archive_manifest.json`. Reverify:

```bash
python3 scripts/archive_shared_hand_checks.py --python-capture \
  artifacts/baselines/execution_descent_diagnostic_20261003/capture/shared_hand_python_descent_diagnostic_20261003
```

See the [diagnostic protocol](../../../docs/rejected_execution_descent.md) and
[open release gates](../../../docs/releases/v1.1.0-acceptance.md).

Validation limits: original Linux verification completed; Windows verified all
177 Git bindings and unchanged normalized contents of five files. A requested
Linux recheck did not start because the approval service timed out twice. Exact
Windows candidate recomputation differs in floating-point last bits and is not
reported as passing. At this archive checkpoint, the repair passed 1,452 Linux
software tests and build, with physics pending. A later
[separate repair smoke](../candidate_attachment_repair_20261003/README.md) passed;
the original failure and checkpoint scope stay unchanged.
