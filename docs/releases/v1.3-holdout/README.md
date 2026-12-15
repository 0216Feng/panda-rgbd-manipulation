[English](README.md) · [简体中文](README.zh-CN.md)

# v1.3 first held-out planning study

**Solve rate met its target. Paired path cost missed its target.** These fixed-model joint-space trials precede any physical pick in Gazebo. No arm commands were sent. Both experimental options remain off by default.

[Trials](trials.csv) · [Statistics and verdict](summary.json) · [Training template curve probe](curve-fit.json) · [Version plan](../v1.3.0-plan.md)

## Three methods on 40 inputs

Each family used 8 new joint layouts with matched seeds and rotating method order. Each planning stage had a 3-second budget. Upstream and accelerated objective runs use RRT*. The latter adds the custom soft cost. Staged search uses RRTConnect, a clearance check and limited-time shortcuts. The comparison changes search strategy as well as computation.

| Task | Upstream | Accelerated objective | Staged |
| --- | ---: | ---: | ---: |
| Baseline free | 8/8 | 7/8 | 8/8 |
| Wide free | 8/8 | 7/8 | 8/8 |
| Baseline barrier | 0/8 | 0/8 | 8/8 |
| Mirrored barrier | 0/8 | 0/8 | 8/8 |
| Wide barrier | 4/8 | 2/8 | 8/8 |
| Total | 20/40 | 16/40 | 40/40 |
| 95% Wilson interval | 35.2%–64.8% | 26.3%–55.4% | 91.2%–100% |
| Tasks with timeouts | 20 | 24 | 0 |
| Cumulative planning interface seconds per task, mean ± sample SD | 7.93 ± 1.58 | 7.53 ± 1.61 | 2.78 ± 2.41 |

Failed tasks can end early. Times cover calls actually made. Across 120 stages of staged search, time to first solution averaged 209 ms with median 52 ms. Maximum stage solve time was 2.909 seconds. Neither RRT* reference reported a comparable first-solution clock. Across 24 staged barrier tasks the minimum sampled clearance was 7.008 mm. Of two barrier tasks solved by accelerated RRT*, one missed the 5 mm clearance target.

## Timing and path quality with 95% intervals

The [additional statistics](intervals.json) come from a [read-only replay](../../../scripts/diagnostics/replay_holdout_intervals.py) that checks the original table and decision summary. These descriptive results leave the registered criteria unchanged.

| Metric | Sample | Estimate | 95% interval |
| --- | ---: | ---: | ---: |
| Upstream timeout rate | 20/40 | 50% | 35.2%–64.8% |
| Accelerated objective timeout rate | 24/40 | 60% | 44.6%–73.7% |
| Staged timeout rate | 0/40 | 0% | 0%–8.8% |
| Staged median time to first exact solution | 120 stages | 52 ms | 9–72 ms |
| Staged median of minimum sampled barrier clearance | 24 tasks | 7.307 mm | 7.139–9.396 mm |
| Median paired difference in cumulative planning interface time per task | 20 pairs | −8.901 s | −8.938 to −8.878 s |

Staged median first solution times for pre-grasp, transfer and return were 39, 343 and 69 ms. Both RRT* arms lack historical first solution times. Interface differences subtract upstream from staged on jointly solved tasks only. RRT* typically searches until the time budget expires, so these savings include earlier termination and cannot be attributed to the cost kernel alone. Only 4 matched clearance pairs were available, too few for a finite two-sided median interval.

Timeout rates use Wilson intervals. Overall first solution time uses 10,000 whole-task bootstrap draws with seed 13013. Other supplemental medians use conservative two-sided sign-test intervals, left empty for fewer than 6 observations. Intervals assume independent inputs and generalization is limited by the 5 template families.

## Decision

- Staged search alone solved 20 inputs. Upstream alone solved 0. The paired difference was +50 percentage points. Subtracting the bounds of 97.5% Wilson intervals on the two discordance probabilities gives a conservative approximate 95% interval from +22.1 to +66.7 percentage points.
- Exactly 20 paired successes met the sample minimum. Relative reduction divides the difference by upstream cost in each pair. The median was **−0.0081%**, with a 95% paired bootstrap interval of **−0.0153% to −0.0021%**, below +5%. The bootstrap used 10,000 draws and seed 13013.
- The 16 free-space pairs closely approached the sum of joint-space straight-line distances. The 4 wide-barrier pairs showed reductions of +7.27%, +2.27%, −8.37% and +16.99%. The other 20 staged successes have no upstream cost to compare.
- These 40 inputs cover only 5 template families. Intervals depend on sampling assumptions. The 40/40 count describes planning in these fixtures and gives no hardware or physical pick completion rate.

## Diagnosis and disposition

Case 32 showed a cost regression. A separate numerical probe on the original baseline and wide templates fixes stage endpoints and optimizes two sinusoidal basis functions with L-BFGS-B. Re-evaluation at 500 intervals per stage gave 0.49% and 0.69% reductions versus straight segments. These are local improvements for this parameterization. The probe omits collisions and time parameterization and gives no global bound.

The point estimate failed, so sampling only to narrow the interval is unwarranted. Preserve the 5% criterion, free-space cases and failures. Next isolate differences between the shared evaluation cost and the search objective on training templates. Any tuned method needs new, independent confirmation.

Against the 20 fixed upstream successes, all 16 free-space cases have individual cost reduction caps below 5%. The median reduction is bounded above by **3.86605%** under nominal kinematics. This post-study analysis leaves the failed verdict unchanged. See the [derivation, per-case bounds and model checks](ceiling.md).

## Replay

Commit `ee658cb9`, registration digest `85e3f7e9f33b5fd27db8637c071e07737d5beccb1986880c18df170ca73c8645`. The first registration at `210bd89c` failed an empty-prefix check with 0 trials run. The two plans matched on layouts, seeds, budgets, criteria and planner source. Raw records remain in separate directories. Each CSV slot corresponds to `trial_NNN/launch.log` and `slots/NNN.terminal.json`.

```bash
# From the original clean installation, with the ROS environment sourced
study=artifacts/runs/v13-holdout-ee658cb9
python3 -B scripts/diagnostics/run_v13_holdout.py review --directory "$study"
python3 -B scripts/diagnostics/report_v13_holdout.py "$study"
```

Use a clean checkout of the tested commit. For fresh collection use a new directory separate from the original replay. Each input runs once per method with a batch limit of 24. Stop on errors and retain partial records.

```bash
set -e
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --parallel-workers 2 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DPANDA_FAST_SOFT_COST=ON \
  -DPANDA_FEASIBLE_FIRST=ON -DPANDA_SERIALIZED_SENSOR_BOUNDED_RENDER_DEFERRAL=ON \
  -DPANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX=ON -DPANDA_NATIVE_CLOCK_RECOVERY_PROBE=OFF
source install/local_setup.bash
mkdir -p artifacts/runs
study=artifacts/runs/holdout-local
lock=artifacts/runs/plan.lock
python3 -B scripts/diagnostics/run_v13_holdout.py register --directory "$study" --lock "$lock"
for size in 3 12 21 24 24 18 18; do
  python3 -B scripts/diagnostics/run_v13_holdout.py next --directory "$study" --lock "$lock" --batch-size "$size"
done
python3 -B scripts/diagnostics/report_v13_holdout.py "$study"
```
