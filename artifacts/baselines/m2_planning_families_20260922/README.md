[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 MoveIt Planning-Family Integration Evidence

This compact planning-only artifact was generated from commit `2a34511`. Both
matrices share source fingerprint
`049673c7db66157adaf7ce0abafce50041bd8739c3c835fab5ff2b0916ac8452`.
Every trial used a fresh Gazebo/MoveIt PlanningScene and stopped before arm or
gripper execution.

## Result

| Matrix | OMPL / RRTConnect | Pilz / PTP | STOMP / STOMP |
| --- | ---: | ---: | ---: |
| Obstacle-free baseline | 1/1 | 1/1 | 1/1 |
| `center_tall_barrier` | 1/1 | 0/1 | 0/1 |

The baseline confirms that all three named MoveIt pipelines were loaded and
could produce a strict-feasible grasp candidate under the same task contract.
It is an integration check, not a reliability estimate.

The center barrier exposes method-specific behavior:

- OMPL/RRTConnect found a strict-feasible detour; selected minimum obstacle
  clearance was `3.7 mm`.
- Pilz/PTP generated direct point-to-point paths with signed obstacle
  penetration from `-65.3 mm` to `-93.2 mm`; all four grasp yaws were rejected.
- STOMP loaded correctly but reported no valid solution after 1001 iterations
  for each of the four grasp yaws.

Both failures remain in the denominator. They show collision rejection and
optimizer convergence behavior; they are not startup failures. The combined
six trials do not meet the M2 sample-size gate, which remains at 90 planning
trials.

![Obstacle-free planning-family comparison](baseline/planning_summary.svg)

![Center-barrier planning-family comparison](center_barrier/planning_summary.svg)

## Evidence Layout

Each matrix directory contains:

- `planning_trials.csv` and `summary.json`: compact trial and aggregate data;
- `results.jsonl`: candidate-level outcomes, including failed collision paths;
- `planning_summary.md` and `.svg`: generated human-readable comparison;
- `experiment_config.json`: exact runner arguments;
- `source_manifest.json`: SHA-256 fingerprints of source, launch, config, and
  test files;
- `grasp_ablation.*`: deterministic replay of candidate ranking where strict
  candidate sets exist.

Raw ROS/Gazebo logs and generated worlds remain local under `artifacts/runs/`.
The experiment design and interpretation are recorded in
[ADR 0003](../../../docs/adr/0003-multi-pipeline-planning-benchmark.md).

## Reproduction

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

python3 scripts/run_grasp_candidate_benchmark.py \
  --trials 1 --planning-family-suite --timeout-s 120 \
  --output-dir artifacts/runs/m2_planning_family_baseline

python3 scripts/run_grasp_candidate_benchmark.py \
  --trials 1 --planning-family-suite \
  --challenge-obstacles --challenge-scenario center_tall_barrier \
  --timeout-s 120 \
  --output-dir artifacts/runs/m2_planning_family_center_barrier
```
