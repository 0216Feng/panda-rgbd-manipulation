[English](roadmap.md) · [简体中文](roadmap.zh-CN.md)

# Panda RGB-D roadmap

**Research question**　When an obstacle keeps moving during a seven-axis pick or transfer, how should the arm use timestamped depth observations, measured stopping behavior and payload state to choose between waiting, retiming, repairing a path and replanning?

The primary audience is manipulation and motion planning engineers. Use C++ for measured computational bottlenecks and ROS 2 and Python for integration, experiments and replay. Each contribution should explain the problem, prior methods, design decisions, cost, evidence and failure conditions.

## Starting point and scope

- The [v1.1 two-backend baseline](../artifacts/baselines/v1.1.0/README.md) covers 140 static-layout pick-and-place tasks and 20 in-motion stops. Preserve that evidence.
- The [v1.2 recovery candidate](releases/v1.2-crossings/README.md) completed 30/30 Gazebo trials across three speed and delay combinations with 6.89 mm mean placement error. All 30 interruptions occurred before grasping. The obstacle stopped on path invalidation and the tracker latched its position. No crossing obstacle contact was observed in 2,486,795 physics steps. Continuous motion and loaded disturbances need separate experiments.
- Recomputing the [same trial data](releases/v1.2-crossings/trials.csv) gives 29/30 placements within 10 mm and 10/30 within 5 mm. Predicted lead in trials 20 and 30 was 0.10 s along the planned trajectory. Measure observation-to-standstill latency and minimum clearance separately.
- Publication of v1.2 remains paused. Work branched from `9e31168` and retains the candidate package version. Identify results by commit and installation digest. See the [development record](releases/v1.2.0-plan.md) and [release ledger](releases/README.md). Retrieve the old roadmap with `git show 9e31168:docs/roadmap.md`.

## Version plan

Durations are estimates. Evidence determines progression. Research targets leave earlier acceptance rules unchanged.

| Version | Question and deliverable | Comparison and exit criteria | Estimate |
| --- | --- | --- | --- |
| v1.2 | Can the arm cancel, verify standstill and finish after interruption? | Preserve 30 trials, 102 fault challenges and the [candidate criteria](releases/v1.2.0-acceptance.md). Decide publication separately. | Frozen candidate |
| [v1.3](releases/v1.3.0-plan.md) | Can Jacobian conditioning consume less search time? Deliver an opt-in C++ implementation and profile. | Match inputs and budgets. Target ≥50% less time per cost call, ≤5 percentage points solve-rate loss versus upstream on held-out cases and verify path quality. | 3–4 weeks |
| v1.4 | Can the arm predict simultaneous occupancy when the obstacle keeps moving? | Compare fixed swept boxes with arrival-time checks during approach, loaded transfer and placement. Include speed changes, reversals, brief occlusions and clear controls. Report missed conflicts, false stops, minimum clearance, latency percentiles and contacts. | 4–6 weeks |
| v1.5 | Which recovery costs least under the same disturbance? | Compare waiting, unconditional global replanning and online selection. Filter infeasible candidates before comparing retiming, local repair and global search. Target ≥20% lower task time and ≥30% fewer avoidable global replans. | 4–6 weeks |
| v1.6 | Can interrupted transfers still place accurately? | Compare open-loop, visual correction and visual plus drift compensation. Hold out targets and loads. Target ≥90% of all attempts within 5 mm and returned home. Report drops and timeouts. | 3–5 weeks |
| v2.0 | Which simulation assumptions transfer to hardware? | Prepare interfaces, calibration and error budgets in parallel. Start with motion-disabled replay. With equipment, separate authorization and supervision, compare at least 20 hardware attempts against the simulated task. Retain failures. | Hardware dependent |

## Flagship experiment

1. **Independent obstacle motion.** Match external trajectories, joint starts, loads, sensor degradation and deadlines. Supply only observations available at decision time. Use simulation ground truth for independent scoring and disclose any existing online dependence. Retain the original latched scenario for regression.
2. **Two simple controls.** Wait and recheck the remaining trajectory, or stop and always replan globally. Give all policies identical observation and execution constraints. Sensor replay supports diagnosis. Policy comparisons require closed-loop execution from matched initial conditions.
3. **Feasibility before efficiency.** Check payload, joints, velocity, acceleration and space-time conflicts. When no option is feasible, remain stopped and record why. Require full observation with zero obstacle contacts. Stop expansion on missed contact or missing feedback.
4. **Comparable denominators.** Use simulation time for task duration and wall time for computation. Compare durations on paired successes and report solve rates and timeouts across all attempts. A global replan is avoidable only when a lighter policy completes the matched case under the same constraints.

## Engineering and presentation

Reproduce a counterexample and a healthy control, freeze the main variable, then run a focused screen, ablations, held-out evaluation and impact-based expansion. Preserve failures, commit, parameters, inputs and receipts. Report counts, paired differences, 95% intervals, means and sample standard deviations. Keep obstacle behavior independent of the method being tested.

Each version should include runnable commands, a design rationale, auditable data, failure analysis and a bilingual result page. Show matched trajectories side by side with detection, stopping, planning and recovery times. Use only verified results on the résumé. Keep force control, dual arms, open-set recognition and learned grasping as optional extensions.
