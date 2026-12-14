[English](nominal_timing_retry.md) | [简体中文](nominal_timing_retry.zh-CN.md)

# Bounded retry for nominal carry timing

The second live prefix-admission trial failed nominal prevalidation. Its
original log shows a planner response entering validation, followed by a
negative path velocity in the stock MoveIt time-optimal adapter. The other
branch was independently above the 4.5 rad joint-length lower bound. These
are not the same failure. Six exact read-only planning requests (three per
archived input) passed the original 4.5 rad limit without reproducing the
timing error. This does not replace either live result or establish a cause
from the 0.00089 rad start difference.

The default-off private server parameter `private_nominal_timing_retry`
requires the existing bounded sparse route. The wrapper delegates to the
[stock MoveIt adapter](https://github.com/moveit/moveit2/blob/jazzy/moveit_ros/planning/planning_response_adapter_plugins/src/add_time_optimal_parameterization.cpp).
It tags that adapter's failure only if a path was present; generic planning,
collision, and validation failures do not qualify. At most one retry is
allowed for the nominal `APPROACH_WORLD` to `ATTACHED_TRANSFER` request,
on the same authoritative scene, using only the remaining original planning
and wall budgets. The failed response is not a seed. Validation before and
after TOTG and the original path constraints and sample limits remain in place.

The guarded Python collector can explicitly enable this diagnostic with
`--private-nominal-timing-retry`. Normal launches leave it off. Log readback
reconciles the one extra planner context with an ordered, owned timing-refusal
receipt and the request's original budget. It is not per-RPC correlation.
A successful replan still has to pass the downstream path-length and measured
execution gates; archived failures are not promoted.
