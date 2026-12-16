[English](README.md) · [简体中文](README.zh-CN.md)

# v1.3 motion planning acceptance

**All 8 registered checks passed.** With 3 seconds per stage, staged planning found exact solutions on all 40 fresh inputs. Solve rate exceeded upstream RRT* by 50 percentage points. Median integral cost fell by 40.81% across 24 barrier pairs against stock RRTConnect. The two comparisons measure feasibility and path quality separately.

![Solve rate and individual paired cost reductions](results.svg)

[Download the offline explorer](explore.html?raw=1) · [Trial table](primary.csv) · [Statistics and decision](summary.json) · [Registration and model digests](registration.json) · [Stage records](primary.json)

## Where the savings came from

On wide barrier case 2, both RRTConnect methods found exact solutions with minimum sampled clearances of 12.085 and 12.160 mm. The staged method finds a feasible path first, then spends remaining time trying smooth curves and local shortcuts around obstacles. It accepts only improvements that pass motion validation.

| Stage | Stock RRTConnect | Staged |
| --- | ---: | ---: |
| Pre-grasp | 1.366 | 1.365 |
| Transfer | 6.899 | 3.731 |
| Return | 6.374 | 2.349 |
| Total | 14.639 | 7.446 |

Stage values are rounded independently. Cost integrates over joint-space arc length with density terms for the smallest translational Jacobian singular value and distance to joint limits. All final checks use post-adapter trajectories at a maximum joint step of 0.01 rad. Cost reductions do not measure execution time savings.

## Acceptance criteria

| Metric | Result | 95% interval | Requirement |
| --- | ---: | ---: | ---: |
| Solve rate, staged minus upstream RRT* | +50.00 percentage points | +22.14 to +66.70 | Lower bound ≥−5 points |
| Median barrier reduction, 24 pairs | +40.81% | +23.94% to +45.02% | At least 20 pairs, lower bound ≥5% |
| Median free-space reduction, 16 pairs | +0.402% | +0.317% to +0.501% | Lower bound ≥−1% |
| Staged minimum sampled clearance | 7.095 mm | Per task | ≥5 mm |

Subtract staged cost from stock RRTConnect cost and divide by stock cost on each matched input. Subtract the 97.5% Wilson bounds for the two discordant events to obtain an approximate conservative paired rate interval. Resample whole pairs independently by scene with 10,000 draws and seed 13013. The primary study passed without an extension. These observations cover 5 templates with 8 fresh layouts each. Generalization beyond them remains untested.

- Costs fell on 22 of 24 barrier pairs. Cases 7 and 38 increased by 4.76% and 1.00%. The primary comparison retains all 15 stock barrier paths with clearance below 5 mm. On the 9 pairs where both methods met 5 mm, median reduction was 45.30%. This supplementary comparison has no effect on the decision.
- [Within-solve improvement](refinement.json) compares the first solution and refined path before post-processing. Median reductions were 50.29% for barriers and 12.46% in free space. This measures the contribution of refinement separately from the stock comparison.

## Four methods

| Method | Exact tasks | Exact barrier tasks | Timed-out tasks | Median first solution per stage | Searches over 3 seconds |
| --- | ---: | ---: | ---: | ---: | ---: |
| Upstream RRT* | 20/40 | 4/24 | 20 | 116 ms | 99/103 |
| Accelerated objective RRT* | 17/40 | 1/24 | 23 | 263 ms | 91/98 |
| Stock RRTConnect | 40/40 | 24/24 | 0 | 28 ms | 0/120 |
| Staged | 40/40 | 24/24 | 0 | 46 ms | 0/120 |

Each method ran once per input in rotating order. Stock RRTConnect retained MoveIt’s default extension range and simplification. Upstream and accelerated RRT* returned 20 and 23 approximate solutions respectively, excluded from exact counts. All methods used the same configured budget. Measured overruns and reported timeout errors have separate counts. Stock RRTConnect is timed from search start to the end of its first connection search with successful post-processing required. Staged time starts at solver entry and records both time to first exact solution and total duration. Clock boundaries differ slightly. First-solution statistics include exact stages only.

Across 120 stages the longest staged solver call was 2.907 seconds rounded up. The 95% whole-task bootstrap interval for median first time was 14–65 ms. Stock RRTConnect typically found its first solution earlier. Staged search spent remaining time improving the path. Accelerated objective RRT* illustrates that faster cost evaluation alone does not guarantee better solve rates.

## Verification and reproduction

Tested commit `3e5db052`. [Forward](forward.json) and [reverse](reverse.json) checks covered cases 10 and 76 and their controls with 4/4 staged exact solutions. [Training and historical probes](../v1.3-cost/native-connect-diagnostics.json), the [pooled study](../v1.3-holdout/README.md) and [prior insufficient overlap](../v1.3-split/README.md) remain separate. Registration digest `773d1a45f23f70890077a0d11571a274ed07b5e9a85e8ff0203b2521c19142b7`.

[Earlier timing rounds](../v1.3.0-plan.md) reduced mean cost evaluation time over four matched stages from 1677.3 to 460.3 ns, down 72.56% against a 50% requirement. The [current numerical audit](primary-kernel.json) ran 1,666,760 spot checks with maximum relative error 5.97×10⁻¹³, below 10⁻⁸. Rank-deficient, nonfinite and unsupported inputs fall back to the reference computation.

The first commands replay the current public records offline. The second block reproduces the planning experiment in a separate clean checkout of the tested commit with ROS Jazzy. It creates a fresh directory and repeats the same inputs without adding qualification credit. Both planning options default to off. All trials are plan-only.

~~~bash
python3 -B scripts/verify_v130_planning.py
python3 -B scripts/render_v130_planning.py --check
~~~

~~~bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --parallel-workers 2 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPANDA_FAST_SOFT_COST=ON -DPANDA_FEASIBLE_FIRST=ON \
  -DPANDA_SERIALIZED_SENSOR_BOUNDED_RENDER_DEFERRAL=ON \
  -DPANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX=ON -DPANDA_NATIVE_CLOCK_RECOVERY_PROBE=OFF
source install/local_setup.bash
set -e
mkdir -p artifacts/runs
study=artifacts/runs/dual-local
lock=artifacts/runs/plan.lock
mkdir "$study"
for order in forward reverse; do
  python3 -B scripts/diagnostics/run_feasibility_screen.py --dual --execute "$order" \
    --directory "$study/$order" --lock "$lock"
done
python3 -B scripts/diagnostics/run_v13_holdout.py register --dual --directory "$study/primary" --lock "$lock"
for size in 4 12 24 24 24 24 24 24; do
  python3 -B scripts/diagnostics/run_v13_holdout.py next --batch-size "$size" \
    --directory "$study/primary" --lock "$lock"
done
python3 -B scripts/diagnostics/report_v13_dual.py "$study"
~~~
