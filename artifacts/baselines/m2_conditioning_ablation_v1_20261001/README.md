[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Conditioning Ablation V1: Complete Study

Runtime source: `be947215d80a5f34c90d012b6df467b78f759e24`.
[Predeclared protocol](../../../docs/protocols/conditioning_ablation_v1.md).
Five fixed joint tasks x PRM/RRTstar x original/control/custom x three seeds =
90 attempts. **64 audited plans; no evidence, native or worker-timeout faults.**
This is joint-space planning, not a physical grasp cohort or stable acceptance.
The custom objective did **not** meet either descriptive improvement target.

## Outcomes

| Planner | Original | Cost-disabled control | Custom objective |
|---|---:|---:|---:|
| PRM | 15/15 | 15/15 | 15/15 |
| RRTstar | 8/15 | 8/15 | 3/15 |
| Combined | 23/30 (76.7%) | 23/30 (76.7%) | 18/30 (60.0%) |
| Barrier plans meeting 5 mm margin / all barrier attempts | 3/18 | 4/18 | 5/18 |

Success counts, including failures

Against each reference there are 17 matched successful pairs, spanning four task
families and both planners. Median common diagnostic cost reduction is
**-0.00126% vs original** and **-0.00805% vs control**, below the predeclared 5%.
All-attempt success-rate loss is **16.7 percentage points**, above the 10-point
limit. Successful-pair selection excludes failed trajectories, so it cannot
establish an overall benefit. No statistical significance or general performance
claim is made. Near-zero reductions on free tasks reflect nearly identical paths.

Conditional cost comparisons
Measured clearance and 5 mm quality threshold
Pipeline call time, retaining failures

## Failure And Scope

All 26 failed tasks are RRTstar attempts. Original and control each fail eight
transfers; custom fails eight transfers and four returns to start. Baseline and
mirrored barrier transfers fail in all modes/seeds. Custom additionally loses
four free-task returns; callback computation overhead is a hypothesis requiring
profiling, not an established cause. Keep the upstream planner as the default.
Do not enlarge budgets or relax quality thresholds retroactively.

Collision-free plans below 5 mm remain audited plans but fail the separate
quality margin. Free-space clearance is not applicable, not zero. Three seeds
per group provide weak reliability evidence; group Wilson intervals and
success-only means/sample deviations/counts are in summary.
Timings include adapters, retiming and audits; planned duration/acceleration
are not measured physics. Common L2 diagnostic cost is not identical to OMPL's
weighted state-space objective. The arm-only fixtures do not establish matched
physical gripper inputs, perception or Python/MTC full-task performance.

## Traceability And Reproduction

CSV, study manifest,
archive manifest, [2,186 verified source bindings](source_bindings.json),
all 90 native captures and worker logs are retained. Every source hash was checked
against Git; installed artifacts/dependencies/collision models match globally,
and scene/start/goals/stages match within pairs. Earlier probes and the six-cell
subset remain separate. The plot manifest hashes original observations before
archive path/whitespace normalization; original file hashes are retained.

Post-cohort software checks: 888 pytest cases passed;
13 existing release records and their local tags verified. Runtime code did not
change during the cohort. This report adds no stable release or remote upload.

Run the protocol command from its clean built runtime commit. To reproduce plots,
use Python with Matplotlib/NumPy (Ubuntu `python3-matplotlib`); no GUI is needed:

```bash
python3 scripts/plot_conditioning_ablation.py \
  --study artifacts/runs/conditioning_ablation_v1_full_20261001 \
  --output artifacts/runs/conditioning_figures_new
python3 scripts/archive_conditioning_ablation.py \
  --study artifacts/runs/conditioning_ablation_v1_full_20261001 \
  --figures artifacts/runs/conditioning_figures_new \
  --output artifacts/baselines/conditioning_archive_new
```

Tools refuse existing outputs; the archive rechecks native/CSV outcomes and
recomputes summary statistics. Figure axes are shared English; this caption and
analysis are bilingual. Follow-up: profile callback cost with a separately frozen
protocol revision, preserve this negative cohort, and continue the unchanged
[v1.1.0 gates](../../../docs/releases/v1.1.0-acceptance.md). No formal release is completed.
