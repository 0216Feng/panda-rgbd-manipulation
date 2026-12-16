[English](README.md) · [简体中文](README.zh-CN.md)

# Optimizing planners under three time budgets

**At 3 seconds, staged planning and BIT* each solved 40/40 inputs, while Informed RRT* solved 21/40.** BIT* also solved every task at the lower budgets. All 24 staged barrier paths at 3 seconds achieved 5 mm sampled clearance, compared with 9/24 for BIT*. The median cost reduction against BIT* was 4.78%, short of 5%.

![Exact solve rate, barrier clearance and matched cost over three budgets](budgets.svg)

[Protocol](protocol.md) · [Build and registration](registration.json) · [360 trials](trials.csv) · [Stage records](trials.jsonl) · [Decisions and intervals](summary.json) · [Diagnostics](diagnostics.json)

## Effect of the budget

Cells show exact tasks out of 40, followed by barrier tasks meeting clearance out of 24. All timeouts, approximate paths and adapter failures remain in the denominator. Counts use actual final outcomes, with budget overruns reported separately.

| Stage budget | Informed RRT* | BIT* (graph pruning off) | Staged |
| --- | ---: | ---: | ---: |
| 1 second | 20 / 2 | 40 / 11 | 26 / 10 |
| 2 seconds | 19 / 1 | 40 / 9 | 39 / 23 |
| 3 seconds | 21 / 1 | 40 / 9 | 40 / 24 |

Each budget reuses the [original dual-reference study](../v1.3-dual/README.md) inputs and seeds for the same 40 problems across 5 templates. All methods were measured again. Rotate 3 budgets and 3 methods per problem. Budgets are independent executions, so the curves do not describe successive states of one search. The two studies are kept separate.

## Comparisons at 3 seconds

| Change for staged planning | Informed RRT* | BIT* |
| --- | ---: | ---: |
| Solve-rate difference in percentage points | +47.5 | 0 |
| 95% interval in percentage points | +19.94 to +64.46 | −11.16 to +11.16 |
| Matched barrier inputs | 5 | 24 |
| Median barrier integral cost reduction | +23.10% | +4.78% |
| Barrier 95% interval | +7.77% to +27.23% | +0.52% to +9.37% |
| Matched free-space inputs | 16 | 16 |
| Median free-space reduction | +0.370% | +0.372% |
| Free-space 95% interval | +0.310% to +0.494% | +0.311% to +0.505% |

Use the original conservative paired rate interval and 10,000 paired bootstrap draws by scene with seed 13013. All final trajectories use the same post-adapter scoring with maximum joint step 0.01 rad, translational Jacobian and joint-limit penalties.

- Solve rate met the noninferiority criterion against Informed RRT*. Only 5 barrier inputs matched, all from the wide family, below the required 20. A general quality improvement is unsupported.
- Against BIT*, 17 barrier paths improved and 7 regressed. Case 32 showed the largest cost increase at 22.73%, while minimum sampled clearance increased from 0.206 to 8.263 mm. Median reduction was 6.64% among the 9 pairs meeting 5 mm clearance on both sides. This subset cannot replace the full comparison. Both solved 40/40 but the conservative interval extends below −5 percentage points, so statistical noninferiority to BIT* remains unproven.
- Free-space reductions met the maximum 1% regression criterion against both references. This study does not establish a barrier cost advantage of at least 5% against both. The [original release comparison](../v1.3-dual/README.md) retains all its requirements.

## Solver and interface clocks

First times come from the first incumbent callback or the staged solver’s exact seed. At 3 seconds, median first times were 115.8, 14.6 and 44.6 ms respectively. Informed RRT* returned approximate paths on all 19 timed-out tasks. Staged planning timed out on 14 tasks at 1 second and 1 task at 2 seconds. At 1 second, 3 stages lacked first-solution timestamps and are left empty.

| 3-second setting | Informed RRT* | BIT* | Staged |
| --- | ---: | ---: | ---: |
| Exact tasks with each solver time ≤3 seconds | 0/40 | 14/40 | 40/40 |
| Exact tasks with each full call ≤3 seconds | 0/40 | 14/40 | 37/40 |
| Longest observed solver time (s) | 3.063 | 3.012 | 2.906 |
| Longest full call (s) | 3.278 | 3.261 | 3.336 |

Reference clocks cover native search calls. Staged solver duration comes from its plugin. Operations can remain in flight at the deadline. Full calls include MoveIt request and response adapters. Staged cases 3, 7 and 32 each had one full call above 3 seconds at 3.117, 3.011 and 3.336 seconds respectively. Their longest calls at the 2-second setting were 2.890, 2.120 and 2.219 seconds. Preserve all overruns and run a [separate pipeline timing confirmation](envelope-protocol.md).

## Planner identity and limitations

A separate MoveIt plugin registers the native OMPL 1.7 implementations. Both references optimize joint path length and retain default simplification. The staged candidate optimizes the penalized integral with additional planning clearance. Differences include the objective and clearance policy. All methods keep the collision model, inputs, 0.0001 collision resolution and final scorer fixed.

The OMPL direct sampler treats the MoveIt space as a real vector. The plugin checks seven joint coordinates and the start-to-goal joint distance. Waiting for goal samples consumes the same time allowance. BIT* with default pruning segfaulted once on a training problem and once under the debugger. The stack localized it to [OMPL path publication](https://github.com/ompl/ompl/blob/1.7.0/src/ompl/geometric/planners/informedtrees/src/BITstar.cpp#L645-L659). With graph pruning disabled all 8 targeted checks returned complete trajectories. The failure location is known, but the sole cause has not been established. Informed sampling and rewiring remain active. Results apply only to this configuration.

## Independent pipeline confirmation

[Preregistered allocation](envelope-protocol.md) gives each solver 2 seconds and reserves 1 second within the 3-second stage budget. All three methods use this allocation. Run once in rotating order on previously unused inputs 41–80, for 120 trials. Keep these separate from the 360 optimizer comparisons.

| Method | Exact tasks | Exact barrier tasks | Barrier tasks meeting 5 mm | Longest full call |
| --- | ---: | ---: | ---: | ---: |
| Upstream RRT* | 21/40 | 5/24 | 3/24 | 2.338 s |
| Stock RRTConnect | 40/40 | 24/24 | 5/24 | 1.545 s |
| Staged | 39/40 | 23/24 | 23/24 | 1.912 s |

All 8 dual-reference checks and the additional interface deadline check passed. Staged solve rate exceeded upstream RRT* by 45.00 percentage points with a 95% interval of +17.77 to +62.19 points. Median reduction against stock RRTConnect was 35.91% on 23 barrier pairs (28.48% to 47.97%) and 0.403% on 16 free pairs (0.278% to 0.489%). Minimum sampled clearance was 7.013 mm.

Wide barrier case 77 timed out during transfer and never reached the return stage. All 119 staged calls returned within 3 seconds, including this failure. The single-task entry point rejects late results. This measurement covers one MTC planning call with response adapters, excluding process startup and outer task audit. Measured times do not establish a worst-case guarantee on arbitrary machines.

[Registration](envelope/registration.json) · [Trials](envelope/trials.csv) · [Stages](envelope/trials.jsonl) · [Separate verdict](envelope/summary.json)

## Reproduction

The first block replays the original 8 checks, optimizer supplement and interface deadline offline. The second runs the training screen after [building with the acceptance options](../v1.3-dual/README.md). Use a fresh output directory. Offline verification does not require repeating the trial matrix.

~~~bash
python3 -B scripts/verify_v130_planning.py
python3 -B scripts/verify_v130_supplement.py
python3 -B scripts/diagnostics/plot_optimizer_study.py --check
~~~

~~~bash
set -e
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
cmake -S scripts/diagnostics/optimizer_reference -B build/optimizers/build \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PWD/build/optimizers/install"
cmake --build build/optimizers/build -j2
cmake --install build/optimizers/build
source build/optimizers/install/share/panda_optimizer_reference/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p artifacts/runs
python3 -B scripts/diagnostics/run_optimizer_study.py pilot artifacts/runs/local-reference-pilot
~~~
