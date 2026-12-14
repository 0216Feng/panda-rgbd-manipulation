[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioning_single_copy_v1.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioning_single_copy_v1.zh-CN.md)

# Single-Copy Evaluation V1

Predeclared 2026-10-03, before the native cohort. The
[machine protocol](conditioning_single_copy_v1.json) is a new diagnosis, not a
revision of the failed [cache experiment](../../artifacts/baselines/m2_conditioning_cache_ablation_v1_20261002/README.md).

The installed MoveIt 2.12.4 RobotState has a copy constructor but no move
constructor. The current callback copies the request initial state and then
passes the converted local state by value; `std::move` does not remove that
second copy. An optional path evaluates the callback-owned state directly.
The shared metric kernel preserves update/Jacobian/SVD/policy operations;
independent trajectory auditing still owns a by-value state. No shared mutable
RobotState, transform workspace, quantization or collision/audit cache.

## Frozen Matrix

- Baseline free and previously failing baseline barrier fixtures.
- RRTstar custom objective in both modes; seeds 42, 71, 103.
- Two copy modes, balanced alternating order: **12 attempts**.
- Cache capacity zero; 3 s per stage, 14 s task, 40 s capture, 100 s worker.
- Both modes use the same newly built Release binary (`-O3 -DNDEBUG`, no
  fast-math). Bind generated compiler commands, objects and installed binaries;
  check them before/after every trial and reject another checkout's ROS prefix.
- Unchanged collision resolution, stage goals, path-length stopping setup,
  objective weights, bounds and hard-constraint setting; no retry or fallback.
- Every 256th optimized computation independently evaluates the original
  by-value path before local cache updates. Exact metric-field mismatch poisons
  the request and prevents any positive trajectory output. Report sampled
  checks/failures and effective mode. Reference timing overhead stays included.

## Decision And Boundaries

Require complete, source/install/model-bound evidence without parity/native/
worker faults; at least 15 matched call means, median metric-duration reduction
at least 5%, and no task-plan success loss. The 15-call minimum is prospectively
chosen from the prior source-bound diagnosis: three free stages and two stages
before barrier failure per paired seed. Unreached stages remain missing, not
zero. The old cache experiment's 25%/18-pair target remains failed and unchanged.

Retain every failed task and 5 mm barrier-quality outcome; free-space clearance
is not applicable. Wall-clock search can produce different sample sets even
with matched seeds; nested elapsed sums are not additive or CPU utilization.
This small timing diagnosis cannot establish causality, general quality,
physical success, clean-environment reproduction or stable v1.1.0 acceptance.
Default mode remains unchanged pending evidence. Runtime source/protocol must
be committed and clean before capture, with a new ignored output directory.
The current development build was found to have no optimization flag. This
cohort explicitly selects Release before collecting data. Historical compiler
profiles were not captured, so old elapsed times are not compared with this
cohort. Compiler-command and binary hashes bind this local build; they do not
prove a clean-environment build or certify all upstream library compiler flags.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation_cpp panda_manipulation \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
python3 scripts/run_conditioning_single_copy.py \
  --output artifacts/runs/conditioning_single_copy_v1_20261003
```
