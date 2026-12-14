[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 90-Trial Planning-Family Benchmark

This artifact contains 90 planning-only trials across 30 deterministic,
seeded obstacle scenes and three MoveIt planning families. Each trial started a
fresh Gazebo/MoveIt PlanningScene and stopped before arm or gripper execution.
The results measure strict grasp-candidate prevalidation, not physical grasp
reliability.

## Result

| Pipeline / planner | Strict | Recovery required | Hard failure | Mean planning time | Mean path length | Mean obstacle clearance |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| OMPL / RRTConnect | 16/30 (53.3%) | 12/30 | 2/30 | 39.3 ms | 2.773 rad | 13.0 mm |
| Pilz / PTP | 10/30 (33.3%) | 20/30 | 0/30 | 0.4 ms | 2.117 rad | 14.1 mm |
| STOMP / STOMP | 11/30 (36.7%) | 14/30 | 5/30 | 27.8 ms | 1.864 rad | 12.2 mm (10 measured) |
| **Overall** | **37/90 (41.1%)** | **46/90** | **7/90** | - | - | - |

![Planning-family comparison](planning_summary.svg)

The aggregate strict-success Wilson interval is 31.5%-51.4%. Failed trials
remain in the denominator. `Recovery required` means a globally planned,
collision-scored candidate existed but the direct Cartesian contact path did
not pass the strict 0.98 fraction gate. It is not counted as success and is not
a physical-execution claim. There were no process crashes or trial timeouts.

## Scenario Finding

The controlled matrix exposed a strong directional asymmetry:

| Scenario family | Strict | Recovery required | Hard failure |
| --- | ---: | ---: | ---: |
| Center tall barrier | 7/30 | 17/30 | 6/30 |
| Negative-Y barrier | 30/30 | 0/30 | 0/30 |
| Positive-Y barrier | 0/30 | 29/30 | 1/30 |

This is a useful negative result rather than a release claim: the strict direct
approach gate is biased toward one side of the workspace. Most positive-Y
cases still produced recovery-eligible candidates, which explains why the
execution pipeline may succeed while this strict planning-only gate fails. M2
follow-up work should prevalidate recovery trajectories and re-run this frozen
matrix before claiming broad obstacle-scene robustness.

One STOMP success returned the collision library's unbounded-clearance sentinel.
The report excludes that value from clearance statistics instead of presenting
it as a physical distance; the remaining 10 STOMP clearance samples are used.

## Provenance

- Runtime source commit: `c7cf0f23c24e88018faec3a1ce613715da36bbbb`
- Runtime source fingerprint: `26768de62f14b0af334d9a8696a17e34df513e3b6928f1da1e8cb4439e61b5f2`
- Report-generation commits: `4c28764417119be1c1e19b98b2d6de66cb3f1bf7`, `fef1552680708a8337e648b609ace482187fdc02`
- Immutable `results.jsonl` SHA-256: `94e24ddf81b6a8609544f17342f4973fda3714838204a411ca783ebeb8559819`
- Seed: `42`; workspace jitter: `+/-0.02 m`
- Physical execution verified: **no**

The report-generation commits only sanitize unbounded clearance sentinels and
add scenario-family plus strict/recovery/hard-failure aggregation. They do not
change `results.jsonl`, trial outcomes, or the runtime source manifest.

## Evidence Layout

- `results.jsonl`: immutable candidate-level outcomes for all 90 trials;
- `planning_trials.csv`: compact trial table;
- `summary.json`: planner and scenario-family aggregates;
- `planning_summary.md` and `.svg`: human-readable report and chart;
- `grasp_ablation.*`: deterministic candidate-ranking replay;
- `experiment_config.json`: exact benchmark arguments;
- `source_manifest.json`: SHA-256 runtime source manifest;
- `report_provenance.json`: derivation and integrity record.

Raw ROS/Gazebo logs and generated worlds remain local under `artifacts/runs/`.

## Reproduction

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

python3 scripts/run_grasp_candidate_benchmark.py \
  --trials 30 \
  --planning-family-suite \
  --challenge-obstacles \
  --challenge-jitter-m 0.02 \
  --seed 42 \
  --timeout-s 120 \
  --output-dir artifacts/runs/m2_planning_family_90
```
