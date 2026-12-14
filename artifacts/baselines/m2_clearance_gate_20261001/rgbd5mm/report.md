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
- Mean lift delta: 0.1274 m
- Lift delta stddev: 0.0000 m
- Mean placement error: 0.0022 m
- Placement error stddev: 0.0000 m
- Mean final tilt: 0.00 deg
- Final tilt stddev: 0.00 deg
- Measured target X range: [0.540, 0.540] m
- Measured target Y range: [-0.100, -0.100] m
- Collision-aware direct paths blocked: 1/1
- Mean OMPL planning time: 0.0481 s
- Mean OMPL joint path length: 4.4245 rad
- C++ trajectory telemetry coverage: 1/1 successful trials (100.0%)
- Mean C++ observed trajectory segments: 98.00
- Mean C++ observed joint path length: 55.3535 rad
- Mean C++ maximum joint step: 0.0313 rad
- Mean C++ integrated squared acceleration: 12.1459
- Mean / worst C++ normalized joint-limit margin: -0.0000 / -0.0000
- Raw mean trial time: 130.33 s
- Valid-start mean trial time: 130.33 s

A trial passes only when the pipeline succeeds and Gazebo measurements verify lift height, final placement error, and upright orientation.

Raw success includes infrastructure startup failures. Valid-start success excludes only trials where controller spawners failed before the task began.

## Planner Comparison

| Planner | Raw success | Valid-start success | Infra failures | OMPL time (mean +/- std) | Joint path (mean +/- std) | C++ telemetry | C++ smoothness / max step | C++ mean / worst limit margin | Valid-start trial time (mean +/- std) | Place error (mean +/- std) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| RRTConnectkConfigDefault | 1/1 (100.0%) | 1/1 (100.0%, 95% CI [20.7%, 100.0%]) | 0 | 0.0481 +/- 0.0000 s | 4.4245 +/- 0.0000 rad | 1/1 | 12.1459 / 0.0313 rad | -0.0000 / -0.0000 | 130.33 +/- 0.00 s | 0.0022 +/- 0.0000 m |

## Scenario Breakdown

| Input | Planner | Scenario | Raw success | Valid-start success |
| --- | --- | --- | ---: | ---: |
| rgbd | RRTConnectkConfigDefault | positive_y_barrier | 1/1 (100.0%) | 1/1 (100.0%) |
