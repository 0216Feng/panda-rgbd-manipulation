# Gazebo Physical Pick Benchmark

- Trials: 3
- Physical successes: 3
- Physical failures: 0
- Raw physical success rate: 100.0%
- Raw success rate 95% CI: [43.9%, 100.0%]
- Infrastructure startup failures: 0
- Valid-start task attempts: 3
- Valid-start physical successes: 3
- Valid-start physical success rate: 100.0%
- Valid-start success rate 95% CI: [43.9%, 100.0%]
- Mean lift delta: 0.1272 m
- Lift delta stddev: 0.0008 m
- Mean placement error: 0.0013 m
- Placement error stddev: 0.0004 m
- Mean final tilt: 0.00 deg
- Final tilt stddev: 0.00 deg
- Measured target X range: [0.520, 0.520] m
- Measured target Y range: [0.000, 0.000] m
- C++ trajectory telemetry coverage: 3/3 successful trials (100.0%)
- Mean C++ observed trajectory segments: 34.00
- Mean C++ observed joint path length: 14.0549 rad
- Mean C++ maximum joint step: 0.0313 rad
- Mean C++ integrated squared acceleration: 5.4143
- Mean / worst C++ normalized joint-limit margin: 0.1759 / 0.1754
- Raw mean trial time: 112.18 s
- Valid-start mean trial time: 112.18 s

A trial passes only when the pipeline succeeds and Gazebo measurements verify lift height, final placement error, and upright orientation.

Raw success includes infrastructure startup failures. Valid-start success excludes only trials where controller spawners failed before the task began.

## Planner Comparison

| Planner | Raw success | Valid-start success | Infra failures | OMPL time (mean +/- std) | Joint path (mean +/- std) | C++ telemetry | C++ smoothness / max step | C++ mean / worst limit margin | Valid-start trial time (mean +/- std) | Place error (mean +/- std) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| fallback_chain | 3/3 (100.0%) | 3/3 (100.0%, 95% CI [43.9%, 100.0%]) | 0 | 0.0152 +/- 0.0002 s | 3.2245 +/- 0.3065 rad | 3/3 | 5.4143 / 0.0313 rad | 0.1759 / 0.1754 | 112.18 +/- 6.85 s | 0.0013 +/- 0.0004 m |

## Scenario Breakdown

| Input | Planner | Scenario | Raw success | Valid-start success |
| --- | --- | --- | ---: | ---: |
| rgbd | fallback_chain | baseline_001 | 1/1 (100.0%) | 1/1 (100.0%) |
| rgbd | fallback_chain | baseline_002 | 1/1 (100.0%) | 1/1 (100.0%) |
| rgbd | fallback_chain | baseline_003 | 1/1 (100.0%) | 1/1 (100.0%) |
