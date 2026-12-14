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
- Mean lift delta: 0.1271 m
- Lift delta stddev: 0.0008 m
- Mean placement error: 0.0058 m
- Placement error stddev: 0.0024 m
- Mean final tilt: 0.00 deg
- Final tilt stddev: 0.00 deg
- Measured target X range: [0.540, 0.540] m
- Measured target Y range: [-0.100, -0.100] m
- Collision-aware direct paths blocked: 3/3
- Mean OMPL planning time: 0.0436 s
- Mean OMPL joint path length: 3.4987 rad
- C++ trajectory telemetry coverage: 3/3 successful trials (100.0%)
- Mean C++ observed trajectory segments: 74.67
- Mean C++ observed joint path length: 33.4973 rad
- Mean C++ maximum joint step: 0.0261 rad
- Mean C++ integrated squared acceleration: 8.1402
- Mean / worst C++ normalized joint-limit margin: 0.0000 / 0.0000
- Raw mean trial time: 122.87 s
- Valid-start mean trial time: 122.87 s

A trial passes only when the pipeline succeeds and Gazebo measurements verify lift height, final placement error, and upright orientation.

Raw success includes infrastructure startup failures. Valid-start success excludes only trials where controller spawners failed before the task began.

## Planner Comparison

| Planner | Raw success | Valid-start success | Infra failures | OMPL time (mean +/- std) | Joint path (mean +/- std) | C++ telemetry | C++ smoothness / max step | C++ mean / worst limit margin | Valid-start trial time (mean +/- std) | Place error (mean +/- std) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| RRTConnectkConfigDefault | 3/3 (100.0%) | 3/3 (100.0%, 95% CI [43.9%, 100.0%]) | 0 | 0.0436 +/- 0.0046 s | 3.4987 +/- 0.0361 rad | 3/3 | 8.1402 / 0.0261 rad | 0.0000 / 0.0000 | 122.87 +/- 0.58 s | 0.0058 +/- 0.0024 m |

## Scenario Breakdown

| Input | Planner | Scenario | Raw success | Valid-start success |
| --- | --- | --- | ---: | ---: |
| rgbd | RRTConnectkConfigDefault | positive_y_barrier | 3/3 (100.0%) | 3/3 (100.0%) |
