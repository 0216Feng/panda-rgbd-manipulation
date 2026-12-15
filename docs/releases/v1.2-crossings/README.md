[简体中文](README.zh-CN.md) · [Development plan](../v1.2.0-plan.md)

# Recovering from a moving obstacle during pick and place

**One installation, three scenes, 30 completed tasks.** In Gazebo the Panda arm used depth observations to detect an invalid trajectory, cancelled the active motion and replanned from a measured stop. Each trial completed the pick, placement and return home. All 2,486,795 physics steps were observed with no detected contact with the crossing obstacle.

![Placement error and predicted collision lead by trial](trials.svg)

[Per-trial data and digests](trials.csv) · [Summary and evidence identifiers](statistics.json)

## Results

| Metric | Fast | Delayed | Slow | All |
| --- | ---: | ---: | ---: | ---: |
| Passed | 10/10 | 10/10 | 10/10 | 30/30 |
| 95% Wilson interval | 72.2–100% | 72.2–100% | 72.2–100% | 88.6–100% |
| Observed physics steps | 823,996 | 832,894 | 829,905 | 2,486,795 |
| Mean tracking error (mm) | 4.48 ± 0.65 | 4.34 ± 0.92 | 3.20 ± 0.23 | 4.00 ± 0.86 |
| Predicted collision lead (s) | 2.25 ± 0.74 | 0.73 ± 0.34 | 0.79 ± 0.43 | 1.26 ± 0.88 |
| Cancellation acknowledgement (wall ms) | 1.60 ± 0.32 | 1.62 ± 0.37 | 1.49 ± 0.11 | 1.57 ± 0.28 |
| Invalidation to replan (sim ms) | 918.2 ± 16.3 | 862.6 ± 13.7 | 858.5 ± 18.4 | 879.8 ± 31.8 |
| Lift (mm) | 130.60 ± 5.33 | 128.91 ± 4.96 | 129.12 ± 4.03 | 129.54 ± 4.70 |
| Placement error (mm) | 5.66 ± 2.90 | 7.12 ± 5.46 | 7.90 ± 1.36 | 6.89 ± 3.65 |
| Trial duration (wall s) | 108.7 ± 2.3 | 110.2 ± 4.1 | 109.6 ± 2.1 | 109.5 ± 2.9 |

Continuous metrics are means ± sample standard deviations across trials. Every trial included one cancellation and replan. The 95% intervals describe uncertainty at this sample size within the tested scenarios.

- Trials 20 and 30 had the shortest predicted collision lead at 0.10 s. This measures time along the planned trajectory from the estimated current position to the first predicted colliding sample. Actual braking margin requires a separate measurement.
- Trial 27 had the largest placement error at 19.43 mm against an 80 mm limit. Minimum lift was 118.78 mm. Every trial passed independent home verification with 26 clean process exits.
- Six trials retained one boundary sample each. Observation began strictly after both cancellation callbacks. The stop windows lasted 1.005–1.020 wall seconds. The invalidation-to-replan intervals use simulation time.

## Design and replay

Commit `9551591` used RRTConnect and a prediction horizon of 0.65 s. The obstacle moved along Y from −0.55 m toward +0.55 m and halted at invalidation. Fast and delayed crossings ran at 0.18 m/s with trigger delays of 0.1 and 1.5 s respectively. Slow crossings ran at 0.10 m/s with an immediate trigger. Ten rounds rotated the scenario order. The three qualifying cases and 102 fault challenges are separate.

The previous series at `9e23c45` stopped after the first trial timed out, leaving 29 slots unrun. The new series was registered separately and did not pool earlier trials. See the [failure analysis and expansion rules](../v1.2.0-plan.md).

Source the original ROS installation and set `matrix` to the retained series directory. The commands below perform local verification. Each CSV row maps to a `slot-NNN` directory. The last three columns identify `launch.log`, `launch.steps` and `terminal.json` by SHA-256. Raw captures remain local.

```bash
python3 -B scripts/run_dynamic_series.py review --directory "$matrix"
python3 -B scripts/diagnostics/report_dynamic_series.py "$matrix"
```

Next investigate the short warning intervals in trials 20 and 30, the placement error in trial 27 and the timeout shutdown path in a motion-disabled fixture.
