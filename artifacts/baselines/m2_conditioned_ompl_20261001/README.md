[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Conditioned OMPL Development Checkpoint

Runtime source: `fdabb292feb4e9cea68ed6a5ad7e65f5260750e6`.
Four separate processes, seed 42, RRTstar, unchanged single joint goal, 10 s
planning budget, 45 s launch watchdog. Source and installed binary/interface
hashes are retained. All **four checks** satisfy their contracts: three positive
plans and one expected hard rejection. This is not four successful pick tasks.

| Mode | Task | Typed report | Search cost calls | Joint length (rad) | Diagnostic integral |
| --- | --- | --- | ---: | ---: | ---: |
| Upstream | SUCCESS | Not provided by original plugin | N/A | See task result | N/A |
| Audited control, original cost | SUCCESS | SUCCESS | 0 | 0.435359 | 0.773549 |
| Custom objective | SUCCESS | SUCCESS | 422429 | 0.435374 | 0.773580 |
| Hard margin 0.5 negative control | FAILED as required | FAILED, 3 rejected states | 0 | N/A | N/A |

The objective and control use identical diagnostic integration, including when
that objective is disabled in search. These nearly equal short paths do **not**
show a performance improvement. `search_cost_evaluations` counts objective calls
before the independent trajectory audit, including OMPL's native simplification.
Unknown/failed-path metrics are not interpreted as valid zero-cost trajectories.

All 80 file-to-Git bindings in the four frozen manifests were checked.
Final software regressions: 754 pytest cases and 40 gtest cases pass, plus five
CTest wrappers (799 reported checks, zero errors/failures/skips). Tests are
software contracts, not physical trials.

## Retained Development Failures

- `exploratory_01`: SIGSEGV in goal sampling. MoveIt 2.12.4's goal sampler casts
  its checker to the concrete MoveIt type and calls a verbose overload. A generic
  OMPL wrapper was incompatible. The replacement now derives from that type,
  forwards its overloads, preserves collision checks/cache semantics and stops
  sampling before replacement. [Upstream source](https://github.com/moveit/moveit2/blob/2.12.4/moveit_planners/ompl/ompl_interface/src/detail/constrained_goal_sampler.cpp).
- `exploratory_02`: trajectory succeeded but evidence failed because the older
  generated message did not contain the newly required cost-call counter.
- `exploratory_03`: repaired integration passes, still from a dirty working tree.

Dirty exploratory manifests and original log hashes are retained, but are not
claimed as reproducible Git-bound comparisons. Machine-root strings and log
trailing whitespace are normalized in public copies; original hashes record the
pre-normalization files. The failed GDB attempt using expired launch parameter
files is also retained and does not diagnose the search crash.

The [technical contract](../../../docs/conditioned_ompl.md) describes the density,
unsupported configurations, discrete audit limits and reproduction commands.
Formal multi-scene/seed ablation, full manipulation integration, broader physical
regression and stable v1.1.0 acceptance remain open. No hardware execution or
formal release is claimed. The existing rc.11 tag remains unchanged.

Summary | [Source bindings](source_bindings.json)
