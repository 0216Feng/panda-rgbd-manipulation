[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_grasp_candidates.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](shared_grasp_candidates.zh-CN.md)

# Shared Grasp Candidate Input

Development, 2026-10-03. `grasp_candidate_policy:=shared_palm_v1` is opt-in;
all existing launches retain `legacy`. It addresses one known prerequisite of
the open controlled Python/MTC full-task comparison, not that comparison itself.

One Python geometry module constructs literal `target_cube`-frame `panda_hand`
poses: eight yaw angles (0 to 315 degrees in 45-degree steps), three pitch
families (0/-20/+20 degrees), and a 0.115 m hand-local palm-to-center distance.
MTC receives those same 24 ordered seven-value poses and identities as launch
parameters. `GeneratePose` plus `ComputeIK` consumes them directly, without
resampling or another TCP rotation. The audited approach endpoint must match a
shared goal within 1 mm/0.01 rad; native readback must match the input literals.

The Python generator composes the same object-frame literals with the detected
center, publishes all 24 candidates and their RViz PoseArray, and the actual
prevalidation callback evaluates the complete set once. Tampered identities,
ordering, dimensions, poses, finite values or policy fail closed. Explicit
shared mode requires immediate loaded-path prevalidation, one sample per
candidate, and no additional forced yaw/pitch transform. Legacy recovery
behavior is not asserted equivalent to MTC.

Both use a **known-upright-box orientation prior and observed position**, not
visually measured 6D orientation. The shared +/-20-degree interval follows the
existing Python pitch bound; it is a newly defined common experiment set, not
an improvement over MTC's legacy five-pitch set. There is no fallback to the
legacy set in shared mode. Zero/invalid input quaternion and nonfinite center
are rejected even though the valid input orientation is replaced by the prior.

Predeclared development checks use the default static world and RRTConnect:
installed ROS publisher/readback, a complete native ten-motion plan to object
center `[0.45,-0.08,0.041]`, and an independent measured-state/RGB-D MTC physical
smoke with strict native shutdown. Keep every failed check. Software tests
alone do not establish these runtime outcomes. The four retained captures are
in the [development evidence archive](../artifacts/baselines/shared_palm_checks_20261003/README.md).

The first installed graph capture produced the correct 24 candidates but
failed clean shutdown under `ros2 run`; it remains a failure. A direct installed
entry-point probe then passed publication and graceful exit without residual
processes. The complete native ten-motion plan passed, and one independent
measured-state/RGB-D Gazebo smoke passed: 0.100668 m lift, 0.000217 m placement
error, upright placement and measured return home. All 17 nodes exited cleanly.
These separate checks are not a reliability cohort or a Python/MTC comparison.

Runtime planning/physics source: `729e10d`; corrected graph source: `ea6ddcf`.
The archive verifies 532 source bindings and retains 524 physical pose samples.
It does **not** verify a frozen pre/post installed-binary profile: none was
captured for this development check. That provenance remains a formal-cohort
prerequisite. Default-world direct transfer was not blocked, so this is not a
new obstacle-detour demonstration.

Pre-capture regression: 1,283 Python cases passed in 53.22 seconds; 89 C++
cases and nine CTest wrappers passed (1,372 distinct cases, 1,381 checks).
Post-fix and archive regression: 1,309 Python cases passed in 55.23 seconds.
The C++ rerun passed 89 cases and nine CTest wrappers: 1,398 distinct cases,
1,407 checks overall. All 15 release records and local annotated tags verified.
Reproduce from a new output in a sourced Ubuntu/Jazzy repository root:

```bash
python3 scripts/check_shared_grasp_graph.py --output artifacts/runs/shared_palm_graph_20261003
python3 scripts/run_mtc_plan_smoke.py --task-profile manipulation --scene-profile gazebo_world \
  --grasp-candidate-policy shared_palm_v1 --place-position 0.45 -0.08 0.041 \
  --timeout-s 90 --output-dir artifacts/runs/shared_palm_plan_20261003
python3 scripts/run_mtc_gazebo_smoke.py --native-services --require-clean-shutdown \
  --grasp-candidate-policy shared_palm_v1 --output-dir artifacts/runs/shared_palm_physics_20261003
```

The graph probe requires committed source. Historical reproduction needs the
recorded runtime commit and matching build, not a later binary.

Remaining differences are **not closed**: a shared sensor snapshot, exact
initial nine-variable feedback, planning/IK budgets and policies, contact and
release semantics, retreat distances, recovery, retiming, and per-stage/full
physical success criteria. No formal paired cohort, fixed-candidate ablation,
general reliability gain, clean installation, stable gate or new tag follows
from this input implementation. MTC opens to 0.035 m per finger, while the Python
default is 0.04 m; these contact policies are not yet matched. Next: close these
differences before freezing the full-task comparison protocol.
