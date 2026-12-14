[English](README.md) | [简体中文](README.zh-CN.md)

# Panda RGB-D v1.1.0 simulation results

Derived from the independent formal replay. All strata and failures are counted. Raw observations, logs, file paths and per-trial identifiers stay in the private report. RGB-D supplies the initial object center; Gazebo pose assists payload handling and independent scoring. The sampled guard clearance is not a contact measurement; these results are not hardware validation. 

[Task outcomes](tasks.csv) · [Workflows](comparison.md) · [Planning ablation](planning/README.md) · [Failure analysis](failure/README.md)

![Simulation results](comparison.svg)

![Results by layout](layouts.svg)

### Paired physical outcomes

Counts use the same registered input per pair, one acquisition for both workflows. They describe only the declared simulations; see the pair controls for remaining differences. Stop trials are separate.

| Cohort | Pairs | Both pass | Python only | C++/MTC only | Neither passes |
| --- | ---: | ---: | ---: | ---: | ---: |
| Fixed | 10 | 10 | 0 | 0 | 0 |
| Random | 30 | 30 | 0 | 0 | 0 |
| Obstacle | 30 | 30 | 0 | 0 | 0 |

### Physical measurements

Counts are measured tasks out of all recorded tasks, including failed tasks with valid measurements. N/A means unavailable. Moving-stop trials are excluded.

| Cohort | Backend | Placement measured | Max placement error (mm) | Descent guarded | Min sampled clearance (mm) |
| --- | --- | ---: | ---: | ---: | ---: |
| Fixed | Python | 10/10 | 0.031 | 10/10 | 37.027 |
| Fixed | C++/MTC | 10/10 | 0.031 | 10/10 | 45.000 |
| Random | Python | 30/30 | 2.135 | 30/30 | 36.882 |
| Random | C++/MTC | 30/30 | 2.133 | 30/30 | 45.000 |
| Obstacle | Python | 30/30 | 3.218 | 30/30 | 9.390 |
| Obstacle | C++/MTC | 30/30 | 3.217 | 30/30 | 9.390 |

### Observed lift and upright placement

Measured extrema cover successful physical tasks with both observations. All failed or unmeasured attempts remain in the trial denominator above; moving-stop trials are separate.

| Backend | Successful tasks with both measures | Min lift (mm) | Max final tilt (deg) |
| --- | ---: | ---: | ---: |
| Python | 70/70 | 120.449 | <0.001 |
| C++/MTC | 70/70 | 120.446 | <0.001 |

### Task budget accounting

Medians only over successful pairs with matched inputs, starts and placement goals, and verified budget records. Each column has its own median; column medians need not add up. The window starts at task admission and ends at the budget terminal. It is not solver-only time or capture throughput.

| Verified pairs | Backend | Charged task work (s) | Excluded controller wait (s) | Budget window (s) |
| ---: | --- | ---: | ---: | ---: |
| 70/70 | Python | 27.14 | 145.60 | 170.89 |
| 70/70 | C++/MTC | 10.67 | 103.99 | 115.54 |

### Controller bring-up (motion and stop cohorts)

Each verified startup records three single loads and authoritative active states. A missing-reply confirmation is not another load. The table does not imply the controllers stayed active for the whole task.

| Backend | Verified startups | Single loads | Confirmed after missing reply |
| --- | ---: | ---: | ---: |
| Python | 70/80 | 210 | 0 |
| C++/MTC | 70/80 | 210 | 0 |

### Measured return home

Requires a completed return command and independent post-terminal joint feedback. Missing feedback is not a verified return.

| Backend | Verified home observations | Max arm joint error (mrad) | Shortest measured tail (ms) |
| --- | ---: | ---: | ---: |
| Python | 70/70 | 10.00 | 203.07 |
| C++/MTC | 70/70 | 0.10 | 203.36 |

### Initial visual input

The initial target is bound to the registered RGB-D snapshot and checked against a live observation. Offset is not pose accuracy; header age is not sensor-to-action latency. Gazebo pose still assists payload handling.

| Backend | Verified snapshot and guard | Max snapshot offset (mm) | Max guard header age (ms) |
| --- | ---: | ---: | ---: |
| Python | 70/70 | <0.01 | 130.00 |
| C++/MTC | 70/70 | <0.01 | 130.00 |

### Independent stop observations

A controller result is not mechanical stopping latency. The stationary tail after the action terminal is verified from separate joint feedback; none of these records is a successful pick.

| Backend | Verified observations | Median cancel request to action terminal (ms) | Min verified stationary tail (ms) |
| --- | ---: | ---: | ---: |
| Python | 10/10 | 35.83 | 203.34 |
| C++/MTC | 10/10 | 40.33 | 203.40 |

### Recorded failed slots

These labels describe terminal evidence, not root causes. An expected stop that passed its stop criteria is not a failed slot.

| Evidence | Python | C++/MTC |
| --- | ---: | ---: |
| Held feedback timestamp ahead; dispatch refused | 0 | 0 |
| Computation budget exhausted | 0 | 0 |
| Controller failure recorded | 0 | 0 |
| Outcome integrity unverified | 0 | 0 |
| Other or not classified | 0 | 0 |

### Pair controls (70 motion pairs)

Unavailable is not a match. Differences limit the comparison to the measured task implementations, not the isolated effect of either planner.

| Control | Match | Different | Unavailable |
| --- | ---: | ---: | ---: |
| Measured start and RGB-D input | 70 | 0 | 0 |
| Configured placement goal | 70 | 0 | 0 |
| Ordered planning calls and settings | 8 | 62 | 0 |
| Ordered grasp candidate trace | 0 | 0 | 70 |
| Grasp selection policy | 0 | 70 | 0 |

### Obstacle evidence (30 tasks per backend)

The direct probe samples a joint-space line, not the commanded path. No sampled block does not guarantee clearance between samples. Python does not report this same loaded probe.

| Evidence | Python | C++/MTC |
| --- | ---: | ---: |
| Direct probe blocked by registered barrier | 0 | 0 |
| Direct probe blocked by another or unknown object | 0 | 0 |
| Direct probe not blocked at sampled states | 0 | 30 |
| Invalid direct probe record | 0 | 0 |
| Direct probe not reported | 30 | 0 |
| Commanded transfer with finite guard evidence | 30 | 30 |
| Commanded descent with finite guard evidence | 30 | 30 |

### Static scene startup (70 motion tasks per backend)

Counts describe the startup evidence, not task success or a second write. Missing records are not confirmations. Moving-stop tasks are excluded.

| Evidence | Python | C++/MTC |
| --- | ---: | ---: |
| Normal apply acknowledgement | 70 | 70 |
| Confirmed by readback after timeout | 0 | 0 |
| Apply outcome not recorded | 0 | 0 |

### First loaded transfer (70 Python motion tasks)

A publication response is not a motion authorization. Agreement is a separate observation.

| Evidence | Tasks |
| --- | ---: |
| Request followed by monitored agreement | 0 |
| Request without monitored agreement | 0 |
| No request recorded at first transfer | 70 |
| First transfer not reached | 0 |
| Transfer witness unavailable | 0 |
| Transfer witness could not be verified | 0 |

[CSV](strata.csv) | [JSON](summary.json)
