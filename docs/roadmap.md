[English](roadmap.md) · [简体中文](roadmap.zh-CN.md)

# Panda RGB-D roadmap

**Research question**　When an obstacle keeps moving during a seven-axis pick or transfer, how should the arm use timestamped depth observations, measured stopping behavior and payload state to choose between waiting, retiming, repairing a path and replanning?

The primary audience is manipulation and motion planning engineers. Use C++ for measured computational bottlenecks and ROS 2 and Python for integration, experiments and replay. Each contribution should explain the problem, prior methods, design decisions, cost, evidence and failure conditions.

## Starting point and scope

- The [v1.1 two-backend baseline](../artifacts/baselines/v1.1.0/README.md) covers 140 static-layout pick-and-place tasks and 20 in-motion stops. Preserve that evidence.
- The [v1.2 recovery](releases/v1.2-crossings/README.md) completed 30/30 Gazebo trials across three speed and delay combinations with 6.89 mm mean placement error. All 30 interruptions occurred before grasping. The obstacle stopped on path invalidation and the tracker latched its position. No crossing obstacle contact was observed in 2,486,795 physics steps. Continuous motion and loaded disturbances need separate experiments.
- Recomputing the [same trial data](releases/v1.2-crossings/trials.csv) gives 29/30 placements within 10 mm and 10/30 within 5 mm. Predicted lead in trials 20 and 30 was 0.10 s along the planned trajectory. Measure observation-to-standstill latency and minimum clearance separately.
- [v1.2.0 shipped](https://github.com/0216Feng/panda-rgbd-manipulation/releases/tag/v1.2.0) at `09728d12`. [v1.3.0 shipped](https://github.com/0216Feng/panda-rgbd-manipulation/releases/tag/v1.3.0). See the [release notes](releases/v1.3.0.md). See the [v1.2 retrospective](releases/v1.2.0-review.md). Retrieve the old roadmap with `git show 9e31168:docs/roadmap.md`.

## What v1.3 preserves and what can change

**v1.3 establishes the first planning baseline.** Preserve a reproducible implementation, input and output contracts, timing boundaries, collision and clearance checks, the common cost integral and failure records. Search, sampling and trajectory optimization can evolve. Compare each candidate with the baseline on matched inputs before integrating it into dynamic recovery. Staged planning remains opt-in.

| Verified result | Open question |
| --- | --- |
| In the [dual-reference study](releases/v1.3-dual/README.md), staged planning solved 40/40 tasks and upstream RRT* solved 20/40. Median cost fell 40.81% across 24 barrier pairs against stock RRTConnect. | Keep the two references in their respective roles. Dynamic trials must also account for obstacle arrival, payload occupancy and measured braking behavior. |
| In the [optimizer comparison](releases/v1.3-optimizers/README.md), staged planning solved 26/40 at 1 second and BIT* with graph pruning disabled solved 40/40. At 3 seconds the barrier reduction against BIT* was 4.78%, below 5%. Only 5 pairs matched Informed RRT*. | Keep short-budget feasibility and quality against strong references open. Test whether reusing valid path segments speeds recovery. Continue reporting solve rate, cost and clearance separately. |
| With a 3-second solver request, 3 full calls ran over budget. A [separate check](releases/v1.3-optimizers/envelope/summary.json) on new inputs reserved 2 seconds for solving and 1 second for post-processing. It solved 39/40 tasks and all 119 full calls returned within 3 seconds. | Record solver and full call durations separately. In dynamic trials also measure observation-to-standstill and standstill-to-resumption latency. |

## Version plan

Future versions are research proposals with estimated durations. After each release, reassess technical depth, originality, engineering maturity and résumé value. Confirm only the next version’s research question, controls and acceptance criteria. Preserve earlier criteria and failed results.

| Version | Algorithm and deliverable | Validation | Status or estimate |
| --- | --- | --- | --- |
| v1.2 | Cancel after interruption, measure standstill and resume from the observed state. | 30 dynamic recovery trials, 102 fault challenges and [acceptance rules](releases/v1.2.0-acceptance.md). | Released |
| [v1.3](releases/v1.3.0-plan.md) | **Time-bounded planning.** Accelerate cost evaluation in C++, find an exact feasible solution and use the remaining budget to improve it. | Compare solve rate with upstream RRT* and trajectory quality with stock RRTConnect. Retain the optimizer comparisons and full pipeline timing. | Released |
| v1.4 | **Space-time planning.** Check occupancy of the arm, payload and moving obstacle at predicted arrival times. Account for observation latency, braking time and prediction error. | Hold path generation fixed and compare swept boxes with time-indexed checks. Cover approach, loaded transfer and placement with speed changes, reversals, brief occlusion and conflict-free controls. Report misses, false stops, minimum clearance, latency percentiles and contacts. | 4–6 weeks |
| v1.5 | **Incremental replanning.** Use v1.4 to locate invalid segments. Revalidate remaining segments and search-tree branches. Choose among waiting, retiming, local repair and global search. | Compare waiting, unconditional global replanning and online selection. Disable reuse and local repair separately to isolate their contributions. Retain research targets of ≥20% lower task time and ≥30% fewer avoidable global replans. | 4–6 weeks |
| v1.6 | **Closed-loop planning with visual feedback.** Estimate end-effector error and payload drift, correct the remaining path and recheck space-time conflicts. | Compare open-loop, visual correction and visual plus drift compensation. Hold out targets and loads. Target ≥90% of all attempts within 5 mm and returned home. Report drops and timeouts separately. | 3–5 weeks |
| v2.0 | **Planner selection and hardware transfer.** Select the default planner, runtime limits and fallback policy from the accumulated evidence. Prepare interfaces, calibration and error budgets in parallel. | Begin with motion-disabled replay. With equipment, separate authorization and supervision, compare at least 20 hardware attempts against the same simulated task. Retain failures. | Hardware dependent |

## Cross-version experiment

Use the same independently moving obstacle trajectories to answer three questions in sequence. In v1.4, when must the arm stop? In v1.5, how much of the path can it reuse after stopping? In v1.6, can it still place accurately after recovery? Isolate the mechanism under study and report both benefits and costs.

**v1.5 path reuse experiment.** From matched standstill states, compare fresh search, reuse of validated segments and the addition of search-tree reuse at 1, 2 and 3 seconds. Include revalidation and post-processing time. Measure time to first feasible solution, full call time, clearance and cost. Repeat the BIT* and Informed RRT* comparisons at the same budgets and retain regressions and insufficient overlap.

**v1.6 correction experiment.** Hold the recovery policy fixed and introduce target localization error and payload drift separately. Record end-effector error before and after correction, final placement error and extra planning time to isolate the effects of visual updates and path correction.

## Experiment rules

**First v1.4 experiment.** Hold the arm path, payload and obstacle route fixed. Shift only the obstacle start time to produce simultaneous and time-separated crossings of the same region. Independently score conflict time and minimum clearance using simulation ground truth. Check misses and false stops before adding speed changes or occlusion.

1. **Independent obstacle motion.** Match external trajectories, joint starts, loads, sensor degradation and deadlines. Supply only observations available at decision time. Use simulation ground truth for independent scoring and disclose any existing online dependence. Retain the original latched scenario for regression.
2. **Two simple controls.** Wait and recheck the remaining trajectory, or stop and always replan globally. Give all policies identical observation and execution constraints. Sensor replay supports diagnosis. Policy comparisons require closed-loop execution from matched initial conditions.
3. **Feasibility before efficiency.** Check payload, joints, velocity, acceleration and space-time conflicts. When no option is feasible, remain stopped and record why. Require full observation with zero obstacle contacts. Stop expansion on missed contact or missing feedback.
4. **Comparable denominators.** Use simulation time for task duration and wall time for computation. Compare durations on paired successes and report solve rates and timeouts across all attempts. A global replan is avoidable only when a lighter policy completes the matched case under the same constraints.

## Engineering and presentation

Reproduce a counterexample and a healthy control, freeze the main variable, then run a focused screen, ablations, held-out evaluation and impact-based expansion. Preserve failures, commit, parameters, inputs and receipts. Report counts, paired differences, 95% intervals, means and sample standard deviations. Keep obstacle behavior independent of the method being tested.

Each version should include runnable commands, a design rationale, auditable data, failure analysis and a bilingual result page. Show matched trajectories side by side with detection, stopping, planning and recovery times. Use only verified results on the résumé. Keep force control, dual arms, open-set recognition and learned grasping as optional extensions.
