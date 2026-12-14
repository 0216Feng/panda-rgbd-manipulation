[English](private_loaded_reverse.md) | [简体中文](private_loaded_reverse.zh-CN.md)

# Private Loaded Placement Branches

`private_loaded_reverse_seed_v1` is a default-off simulation diagnostic. It uses
the verified shared private prediction service, not the legacy global IK reverse
probe. Existing qualification readers refuse it without separate explicit
development admission. It cannot close an old cohort or award stable acceptance.

For each nominal loaded lookahead it searches three fixed final-place IK seeds,
then checks a complete upward Cartesian reverse path in `ATTACHED_DESCENT` with
unchanged payload, fingers, goals and joint-margin requirements. Reverse paths
only select pre-place joint targets. Every candidate must still pass a private
OMPL transfer and the full forward descent/release/retreat/home chain, under the
original 40-second ledger. Failed paths and numeric joint margins are retained.

Actual execution does not reuse nominal seeds or nominal trajectories. After the
owned full-pose calibration and lift it starts a new search from fresh stationary
measured joints and the exact acknowledged attached payload. Each candidate
suffix starts from the same frozen measured lift state. Before transfer admission
the model/owner epoch, goals, arm (1 mrad), fingers (0.1 mm), payload translation
(2 mm) and orientation (1 degree) are checked again. No budget reset or extra
model application is allowed.

Before starting that measured search, a fresh full-FK/object observation must
already agree with the owned local model within 2 mm/1 degree. A post-lift
settling change is not silently accepted merely because the scene still contains
the old calibrated model.
Both observation callbacks recheck the original owner epoch. The measured search
also checks the original stationary start after observation; it cannot silently
reset that start to hide robot or payload movement during the wait.

Only the transfer trajectory of the accepted complete measured suffix is handed
to the existing shared retiming/controller adapter. Its raw digest is retained
and bound to the actual retiming input. Descents are still rechecked from live
feedback stage by stage. After transfer, fresh full FK/object observations must
agree with the calibrated local payload within the same 2 mm/1 degree bounds;
this is observation, not another calibration or pose write. The placement target
is not translated to measured-start residuals and no nominal reanchor replaces
the calibrated payload. These checks are not a real-hardware safety guarantee.

The released world-box prediction resets its previous local `object.pose`
before assigning the composed world primitive pose. Otherwise a calibrated local
offset could be applied twice; regression tests cover this representation change.

The guarded Python collector combines:

```text
--open-reverse-branch-policy planned_open_reverse_seed_v1
--ompl-pre-place-diagnostic
--loaded-reverse-branch-policy private_loaded_reverse_seed_v1
```

Use the existing clean-source controlled RGB-D/full-pose/shared-numeric flags,
an admitted explicit object goal and a NEW source-bound output declaration.
No force/source/cancel faults, height changes, direct fallback or joint replay are
mixed in. Do not retry recorded failures or extend completed matrices. Private
prediction wall times are labelled separately from exclusive OMPL kernel time;
they are not matched framework performance evidence.

Object measurements here use the existing simulator-pose source. They are not
visual 6D pose estimates, hand-eye calibration or real-hardware measurements.
Use the separate [physical frame readback](physical_frame_readback.md) before
attributing discrepancies to grip slip.
The separately admitted [post-lift refresh](post_lift_refresh.md) can update the
owned model once before transfer; it is off by default and does not weaken the
pre/post-transfer consistency checks.
The separate [gravity-aligned grasp diagnostic](upright_grasp.md) reuses the
bounded approach search for upright box-face candidates without changing the
default tilted eligibility or mixing post-lift refresh.

## Exhausted Nominal Branches

A failed nominal loaded-placement aggregate may continue the existing open
seed search only after replaying its complete owned evidence: the same candidate
and nominal probe index, all three original seed records, recomputed reverse
joint margins, ranked branch coverage and a typed geometric rejection for every
failed forward suffix. No branch becomes executable or successful by this check.
Missing branches, foreign ownership, malformed/nonfinite data, transport errors
and untyped failures still stop the task. The independent reader performs the
same aggregate binding check. The original three-seed limit and cumulative 40 s
budget are unchanged; failed forward histories are retained.

Bounded joint-path-length rejections also retain the original arm waypoints.
The aggregate reader recomputes length and checks the unchanged stage limit,
successful private reply and phase binding before allowing another existing
seed. Scalar-only historical quality records are not upgraded or repaired.

## Pre-Place-First Seed One

The default-off `--use-pre-place-first-ik-seed` collector option replaces only
seed one's IK-at-place/upward preview with IK-at-pre-place/downward preview.
Seeds zero/two, their inputs, three-slot denominator, 40 s cumulative budget,
joint-margin threshold and complete preview requirement stay unchanged. The
probe records `pre_place_first_seed_one_v1` and an explicit direction/endpoint
record. The transfer target is the downward preview's FIRST arm configuration,
not its final place configuration. Returned preview paths are never executed;
fresh measured full-suffix validation and final retiming remain required.

Nominal hints from this direction are labelled
`same_task_nominal_pre_place_ik_seed_v1`, not place-pose IK hints. Only arm seed
coordinates are reused; measured fingers, calibrated payload and execution start
are not replaced. Independent readback binds both requested Cartesian goals,
the accepted IK start, direction and selected pre-place endpoint.

One frozen reconstructed-scene diagnostic completed the downward preview and
one real planning-service query returned a 3.884 rad transfer below the unchanged
4.5 rad limit. This is a single stochastic geometric result, not a causal planner
comparison, fresh scene, physical grasp result or release qualification. Original
5.367 rad rejection and physical payload-drift failure are retained separately.

A later fresh Gazebo diagnostic at `4f2683e` observed two of three seed-one
previews pass, but all six constrained transfer queries timed out. For one query,
even the lower bound from the requested start to the allowed joint goal interval
was 4.84 rad, above the 4.5 rad path cap. No hand command was sent, and shutdown
was clean. This failure is retained in
`refs/notes/preplace-first-full-verification`; the alternative direction does not
yet demonstrate reliable transfer planning or a complete physical task.

## Joint-goal length bound

Before dispatching a private joint-goal transfer, the planner now computes the
Euclidean distance from its requested start to the seven-joint goal tolerance
box. It rejects only when that necessary lower bound exceeds the unchanged
transfer cap (with a small floating-point guard). The existing scene admission
and wall-budget checks still apply. Nominal and measured records bind the skip
to the original probe and seed; a skipped branch has no RPC or trajectory.
Branches not ruled out still require the original complete suffix validation.

Offline replay of the six captured requests skips only query 29: its lower bound
is 4.842 rad, and its original unsuccessful service call took 5.095 s. This is
not a measured task speedup or a change to the original failed result.

## Offline search and timing diagnosis

On the five retained requests, two repetitions per request compared RRTConnect's
automatic range with an explicit range of 0.15. The manager configuration was
read from targeted logs and only that range parameter varied. Both groups
returned **0/10 eligible paths** under the original per-query planning and
validation limits. This reconstructed-scene screen did not control the RNG seed
or run a physical task. The short range is not adopted.

Both automatic-range runs of query 40 reached response timing. One returned a
work-budget rejection at 7.771 s; the other was rejected by the post-timing
collision check for the attached target and auxiliary obstacle. The rejection
deadline is not evidence of preemption inside a response adapter. Separately,
all five requested starts and goal centers passed bounds, collision and attitude
checks. Every sampled straight joint connection had both collision and attitude
violations. These observations distinguish endpoint feasibility, constrained
search and post-timing admission; they do not prove that no detour exists.

### Same-path timing and bounded shortening

Three direct MoveIt detailed-context solves on frozen query 40 produced one
timeout and two geometries. For each geometry, the simplified path and the
interpolated representation from the **same solve** were timed with the existing
TOTG parameters. Timing changed from 0.717 to 0.005 s and from 1.311 to 0.006 s
when using the sparse inputs (6 vs. 2919, and 5 vs. 3621 waypoints). Both timed
representations passed the sampled geometry checks in these two cases, but the
paths remained 4.844 and 6.004 rad, over the original 4.5 rad cap. The dense
pre-timing diagnostic hit its own 4096-sample cap; it is not credited as a
complete pre-timing audit. These are component timings, not task speedups.

A separate bounded OMPL simplification on the two frozen sparse paths, using
Euclidean joint distance and the original scene/attitude validity predicate,
gave 4.741 and 5.805 rad after timing. Both passed the sampled post-timing checks,
but neither passed the path cap. No solver, timing, or shortcut policy is
promoted on this evidence. The next experiment must improve search under the
existing length cap, rather than relax validation or count a shorter runtime as
a task success.

### Search metric screen and sparse private response

On the same five frozen requests with two configured OMPL seeds per request,
the original metric returned 5/10 paths, of which 3 met the offline diagnostic
checks. The Euclidean metric returned 1/10 and met none. Both sides returned
sparse paths; the Euclidean side used a tighter edge spacing to preserve at
least the original segment count. These direct-context runs did not exercise
the request adapters or qualify a physical task. The default metric remains.

The experimental `private_sparse_transfer_response:=true` launch argument
enables a separate RRTConnect configuration only in the private prediction
server, for the existing constrained, seven-joint `ATTACHED_TRANSFER` request.
It clones the stock configuration, changes only returned-path interpolation,
and emits `PANDA_PRIVATE_SPARSE_TRANSFER` with the effective configuration.
The argument is **off by default** and is read at startup. It does not change
edge-check density, the strict pre/post-TOTG adapters, the explicit sampled
post-check, or the 4.5 rad caller cap. Non-transfer requests and other planners
remain on their original route. This is not a release or physical-pass claim.

The controlled Python diagnostic collector can request the same option with
`--private-sparse-transfer-response` alongside its existing constrained loaded
transfer arguments. It checks that the eligible request count matches both
configuration markers and active planner records from one owned prediction
process. This aggregate readback is not per-RPC correlation or a physical
success verdict. Unrequested or missing route evidence is rejected.

### Constraint-aware corridor sampling screen

An isolated MoveIt prototype mixed stock sampling with IK proposals in a box
around the transfer endpoints, extended upward to allow detours. The box guided
sample proposals only; it was not added to the requested path constraints.
Proposals still passed the original attitude, bounds and collision predicates,
and failed proposals fell back to stock sampling. The metric and edge spacing
were unchanged. Each variant used the same configured OMPL seeds; other
sampling randomness was not controlled.

On this 20-query screen, corridor sampling returned 7/10 paths and passed 2/10
offline checks (queries 15 and 40, 3.939 and 3.354 rad respectively, rounded).
The stock group returned 1/10 and passed 0/10. One short corridor path was
rejected after timing because of collision, and other paths exceeded 4.5 rad.
This is evidence for a controlled private-planner integration, not for changing
the default, equating cohorts, or claiming a physical success.

The installed experimental route is enabled with `private_corridor_sampling:=true`
and `private_sparse_transfer_response:=true`. In the controlled Python runner,
use `--private-corridor-sampling` together with
`--private-sparse-transfer-response` and the existing constrained transfer flags.
The private plugin delegates to stock OMPL and installs its mixed sampler only
for the owned constrained sparse transfer. Neither argument is enabled by
default. The original planner validity checker, edge spacing, response adapters,
post-timing checks and caller length limit are unchanged.

The collector requires `PANDA_PRIVATE_CORRIDOR` sampler counters from the same
process as the verified sparse route. These aggregate records verify that the
sampler ran; they do not bind individual RPCs or qualify a physical result.

### Bounded joint expansion

A separate 16-query screen reused the four fresh failed transfer requests. The
isolated projected extension returned four approximate solutions and four
timeouts; none were accepted. Joint-space RRTConnect returned 8/8 exact paths,
4 of which passed the original geometry, timing and length checks. This
comparison does not isolate the difference from the installed stock pipeline:
both offline arms used bounded extensions and fixed goal samples.

The experimental `private_bounded_joint_search:=true` route requires the private
sparse response and is mutually exclusive with corridor sampling. It uses
uniform joint proposals, up to five prevalidated samples inside the original
goal interval, a bounded extension distance, and stock MoveIt collision and
attitude predicates. Edge spacing is no coarser than the original weighted
joint-space bound. The original requested start, response adapters, sampled
post-check and caller length limit remain in force. The controlled runner takes
`--private-bounded-joint-search` and requires owned telemetry. The option defaults
to off and is not physical or release qualification.

An installed bounded-joint replay returned 7/8 validated transfer trajectories,
of which 3 met the 4.5 rad cap. The next fresh Gazebo diagnostic still failed:
one nominal transfer passed service validation, but another hit the path sample
capacity and the old reader stopped at the generic source-error label. No
gripper command was sent. The original failed record is retained.

The sample-cap rejection is now explicit for a fully sourced transfer PLAN.
It returns no trajectory and may only advance the existing bounded branch
search. The 4096-sample cap is unchanged. Wall-budget expiry, malformed
replies and source acquisition failures still stop rather than retry.

The bounded joint route can also shorten an over-limit geometric path without
another planner invocation. It first preserves the verified baseline path and
gives OMPL's simplifier at most 0.60 s of the **remaining original planning
allowance**, with time reserved for rechecking. A separate candidate is adopted
only if it is shorter, preserves the exact endpoints and passes the same
state/edge validity checks before the original deadline. Otherwise the baseline
is kept. Existing timing and length gates still decide admission; shortening
telemetry does not qualify a path or a physical task.

### Verified stationary alignment

The first fresh shortening diagnostic reached pre-grasp and opened the gripper,
but Cartesian alignment reported fraction 1 with only one waypoint. It was
rejected by the unchanged trajectory retimer. A singleton alone does not prove
that the actual arm is already aligned.

The controlled loaded route can continue without motion only after the owned
pre-grasp command and a complete, collision-checked singleton alignment reply.
`/verify_stationary_alignment` computes FK and checks collision and clearance
at the measured state in one full authoritative approach-scene snapshot. It
requires stationary feedback no older than 150 ms, and target errors no greater
than 1 mm and 0.01 rad. The caller rechecks feedback drift and scene/candidate
ownership before recording the no-motion step. This service has no trajectory
output. No repeated waypoint is inserted, and the original two-point retiming
minimum is unchanged. Other steps and incomplete proofs do not use this route.
