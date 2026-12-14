[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_numeric_limits.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](shared_numeric_limits.zh-CN.md)

# Shared Numeric Planning Limits

2026-10-24 failed pose qualification and repair:
source 23aa4d5 retains a Python pre-place fallback crash. Its request used the
loaded `0.03` scale instead of the admitted `0.15` planning scale. Repair 9d2df11
preserves the contract in both placement fallbacks; loaded controller timing
is unchanged. Numeric refusals publish FAILED before SDK dispatch rather than
escaping through task callbacks. Software passes 3825 Python cases; new physical
qualification remains required. No limits change or old-result promotion is made.

The source-bound development evidence
retains 3405 passing software cases and the four declared complete captures.
Both sustained-load cases recover once; no failures from earlier profiles are
regraded or pooled. This does not close formal acceptance.

`shared_planning_numeric_limits_v1` is disabled by default. It narrows four
remaining numeric differences before repeat cohorts; it is not a complete
controlled-comparison or stable-acceptance declaration.

## Effective Profile

| Bound | Explicit Profile | Legacy Behavior Preserved Outside Profile |
| --- | --- | --- |
| Arm OMPL request attempts | 1 | Python 20; native SDK configuration |
| Arm planner-call cap | 5 s, clipped to remaining allowance | Python public 8 s; native connections 10 s |
| Planning velocity / acceleration scales | 0.15 / 0.15 | Python configured default 0.10; native 0.15 |
| Maximum measured recovery retries | 1 | Python legacy envelope 2; native 1 |
| Outer fresh-world coordinator deadline | 240 s, explicitly required | Python default 300 s; native configured deadline |
| Cumulative computation allowance | Original nonreset 40 s | Previous policy is not changed |

The existing private prediction service already has a stricter 5 s bound, so
the new public/native cap uses five instead of increasing that service's limit.
Execution retiming, controller ownership/timeouts, source freshness, contact
rules, geometry, probe and physical thresholds remain unchanged. Legacy Python
recovery contract remains its original upper envelope of two; this profile has
an explicit effective cap of one and refuses a second retry. No hidden default
or old-cohort metadata is rewritten.

## Actual Invocation Evidence

Python records real MoveGroup arm request fields after remaining-budget clipping
and private PLAN request fields before their original saved request is serialized.
Bind public sends to budget admissions and private records to exact saved PLAN
sequences. IK and Cartesian queries are not relabeled as OMPL requests.
Every recorded remaining allowance is independently replayed at that call's
monotonic time against the original computation ledger. Calls outside its active
lifetime or inside controller-excluded waits are rejected, as are planner identity
changes. This is invocation evidence, not a claim of identical search effort.

Native uses an opt-in subclass of the installed PipelinePlanner's two public
virtual plan overloads. It bounds the forwarded timeout, reads the effective
unsigned attempt property and planning scales, records the original remaining
allowance and calls the unchanged SDK implementation. Initial/retry and calibrated
suffix planner instances all use the same factory; histories survive recovery.
Connection, transfer and home stages are also capped at five seconds.

The [upstream PipelinePlanner implementation](https://github.com/moveit/moveit_task_constructor/blob/ros2/core/src/solvers/pipeline_planner.cpp)
uses its attempt property and timeout argument when constructing MotionPlanRequest.
The installed 0.1.8 headers and constructor-property test verify the public API;
that branch reference is not a claim of exact installed binary-source identity.
Native records are actual SDK-call boundary/property evidence, not an independent
wiretap of the internal in-process request builder.

Both runners bind the producer contract to their actual 240 s coordinator
argument. Changing a producer JSON claim alone is insufficient. Different
candidate visitation, IK limits, pipeline fallback/replan strategies, transaction/
cancellation scopes and search architecture remain disclosed and unaligned.
Neither this profile nor a few passing samples justify framework ranking.

## Declared Development Matrix

After complete software tests and a clean commit, run four serial fresh worlds:
native nominal, Python nominal, native full-probe recovery, Python full-probe
recovery. Explicitly enable this profile and the existing 40 s computation
allowance, with outer deadline 240 s for both. Use the same frozen RGB-D snapshot,
initial admission/robot/world, nominal geometry, shared hand/contact/final timing,
v2 paired FK, upright bias, measured recovery, independent physics/trace/rotation/
home and strict cleanup. Recovery cases use the unchanged declared 3 s 8 N pulse.

Retain every failure and noncoverage. No replacements or pooling with older
limits/cohorts. Missing task/result, Stop acknowledgement or owned cleanup stops
the matrix; a failed terminal with confirmed cleanup remains failed and the next
declared case proceeds. Require effective per-call records, actual retry cap and
coordinator limit, plus all existing full-task and independent checks for success.
Recovery continuity is qualified only when recovery actually occurs.

Bounded repeats, remaining policy equivalence, carrying rotation, custom OMPL
quality/ablation, intermittent shutdown, clean reproduction and formal
v1.1.0/M2 acceptance remain OPEN.
