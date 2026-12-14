# Gazebo Physical Pick Benchmark

- Trials: 1
- Physical successes: 1
- Physical failures: 0
- Raw physical success rate: 100.0%
- Raw success rate 95% CI: [20.7%, 100.0%]
- Infrastructure startup failures: 0
- Valid-start task attempts: 1
- Valid-start physical successes: 1
- Valid-start physical success rate: 100.0%
- Valid-start success rate 95% CI: [20.7%, 100.0%]
- Mean lift delta: 0.1272 m
- Lift delta stddev: 0.0000 m
- Mean placement error: 0.0005 m
- Placement error stddev: 0.0000 m
- Mean final tilt: 0.00 deg
- Final tilt stddev: 0.00 deg
- Measured target X range: [0.520, 0.520] m
- Measured target Y range: [0.000, 0.000] m
- C++ trajectory telemetry coverage: 1/1 successful trials (100.0%)
- Mean C++ observed trajectory segments: 34.00
- Mean C++ observed joint path length: 19.4903 rad
- Mean C++ maximum joint step: 0.0313 rad
- Mean C++ integrated squared acceleration: 8.3544
- Mean / worst C++ normalized joint-limit margin: 0.1722 / 0.1722
- Raw mean trial time: 128.73 s
- Valid-start mean trial time: 128.73 s

A trial passes only when the pipeline succeeds and Gazebo measurements verify lift height, final placement error, and upright orientation.

Raw success includes infrastructure startup failures. Valid-start success excludes only trials where controller spawners failed before the task began.

## Planner Comparison

| Planner | Raw success | Valid-start success | Infra failures | OMPL time (mean +/- std) | Joint path (mean +/- std) | C++ telemetry | C++ smoothness / max step | C++ mean / worst limit margin | Valid-start trial time (mean +/- std) | Place error (mean +/- std) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| fallback_chain | 1/1 (100.0%) | 1/1 (100.0%, 95% CI [20.7%, 100.0%]) | 0 | 0.0059 +/- 0.0000 s | 4.4461 +/- 0.0000 rad | 1/1 | 8.3544 / 0.0313 rad | 0.1722 / 0.1722 | 128.73 +/- 0.00 s | 0.0005 +/- 0.0000 m |

## Scenario Breakdown

| Input | Planner | Scenario | Raw success | Valid-start success |
| --- | --- | --- | ---: | ---: |
| rgbd | fallback_chain | baseline_001 | 1/1 (100.0%) | 1/1 (100.0%) |
