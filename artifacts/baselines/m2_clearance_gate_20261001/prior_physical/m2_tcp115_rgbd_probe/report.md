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
- Mean lift delta: 0.1257 m
- Lift delta stddev: 0.0000 m
- Mean placement error: 0.0026 m
- Placement error stddev: 0.0000 m
- Mean final tilt: 0.00 deg
- Final tilt stddev: 0.00 deg
- Measured target X range: [0.540, 0.540] m
- Measured target Y range: [-0.100, -0.100] m
- Collision-aware direct paths blocked: 1/1
- Mean OMPL planning time: 0.0278 s
- Mean OMPL joint path length: 3.4484 rad
- C++ trajectory telemetry coverage: 1/1 successful trials (100.0%)
- Mean C++ observed trajectory segments: 71.00
- Mean C++ observed joint path length: 40.0310 rad
- Mean C++ maximum joint step: 0.0302 rad
- Mean C++ integrated squared acceleration: 8.1002
- Mean / worst C++ normalized joint-limit margin: -0.0000 / -0.0000
- Raw mean trial time: 123.13 s
- Valid-start mean trial time: 123.13 s

A trial passes only when the pipeline succeeds and Gazebo measurements verify lift height, final placement error, and upright orientation.

Raw success includes infrastructure startup failures. Valid-start success excludes only trials where controller spawners failed before the task began.

## Planner Comparison

| Planner | Raw success | Valid-start success | Infra failures | OMPL time (mean +/- std) | Joint path (mean +/- std) | C++ telemetry | C++ smoothness / max step | C++ mean / worst limit margin | Valid-start trial time (mean +/- std) | Place error (mean +/- std) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| RRTConnectkConfigDefault | 1/1 (100.0%) | 1/1 (100.0%, 95% CI [20.7%, 100.0%]) | 0 | 0.0278 +/- 0.0000 s | 3.4484 +/- 0.0000 rad | 1/1 | 8.1002 / 0.0302 rad | -0.0000 / -0.0000 | 123.13 +/- 0.00 s | 0.0026 +/- 0.0000 m |

## Scenario Breakdown

| Input | Planner | Scenario | Raw success | Valid-start success |
| --- | --- | --- | ---: | ---: |
| rgbd | RRTConnectkConfigDefault | positive_y_barrier | 1/1 (100.0%) | 1/1 (100.0%) |
