[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](arm_motion_cancellation.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](arm_motion_cancellation.zh-CN.md)

# Actual Arm Motion Cancellation

The development archive
preserves the original failed probe and separate repaired stop/normal regressions.
Latest software: 3498 cases. Probe success is not physical pick success.

Initial d710d54 stays FAILED: its expected zero hand commands omitted the required
pre-arm open, and the legacy action did not confirm cancellation; the trajectory
returned SUCCEEDED. The correction below is a new source cohort, not regrading.

The development probe is disabled by default. It uses the first real
ExecuteTrajectory pre-grasp command, unchanged shared retiming and dense
collision audit. Its measured stationary nine-joint start and approved/sent
trajectory digest are retained. It never substitutes a fixed delay for motion.

## Trigger and Owned Cancellation

After acceptance, fresh complete joint feedback must demonstrate at least
0.01 rad absolute displacement in one arm joint from the measured command start,
with an advancing source stamp and header/receipt ages at most 0.5 s. Observe
every 0.02 steady seconds for at most two seconds. No motion, missing feedback or
goal completion before the trigger fails the probe; there is no timed fallback.

Use the original owned arm-action cancellation observer: at most one request,
exact goal UUID acknowledgement within five wall seconds, and CANCELED terminal
within five further seconds. Keep the unchanged 5/60 s acceptance/result limits.
The send, acceptance, cancel request, original controller-wait end, operation
completion and failed-task terminal must bind to one nonreset computation ledger.
Missing budget policy cannot skip replay. Exactly one strictly verified initial
hand-open is allowed before arm dispatch, bound to its earlier controller wait
and endpoint. No later hand goal, retry, attachment, arm motion or home command
is allowed. Initial-open scope cannot pass the full hand-task checker.

Task and physical validator remain FAILED with reason
`ompl_to_pre_grasp: development arm motion cancellation probe` even when the
probe audit passes. Source/audit failure, unrelated failure or unconfirmed
cancellation cannot pass by matching that string alone.

## Independent Stationarity

A separate read-only ROS node observes a post-terminal one-second window,
bounded by two seconds. Raw nine-joint values, source stamps and receipt/header
ages are retained. Require at least three advancing tail samples spanning 0.2 s,
maximum receipt/header age and sample gap 0.5 s. The tail must satisfy arm/finger
speed limits 0.02 rad/s and 0.002 m/s and displacement ranges 0.001 rad and
0.0001 m. Final arm displacement from the command start must still demonstrate
at least 0.01 rad motion. Fingers need not move in this arm-only probe.

The observer cannot send controller, stop, home or PlanningScene-write commands.
Its report binds the same goal UUID, measured start and original failed terminal.
Passing verifies this finite observation window, not continuous stationarity,
collision freedom, hardware emergency stop or an industrial safety certificate.

## Declared Development Matrix

After complete software tests and a clean source commit, run one new Python
moving-arm cancellation probe and one separate new normal RGB-D physical
regression. Use the same frozen controlled RGB-D input, original robot/world/
start admission, shared numeric/geometry/contact/timing/FK/recovery policies,
owned arm deadlines and 240 s outer coordinator limit. No simultaneous force
fault, debugger or moving-arm 60-second timeout injection. Retain every attempt;
no replacements, regrading or pooling with earlier profiles.

Record runtime private-prediction build fingerprints before/after each capture
and bind the fingerprint reader and driver. Missing task/result, Stop
acknowledgement, owned cleanup or changed runtime fingerprint stops the matrix.
A failed terminal with confirmed cleanup is retained before the separate normal
regression. A probe SUCCESS is never counted as a successful pick.

This one-arm backend probe is not native/Python fault equivalence, a formal fault
cohort, or proof of physical behavior after an actual 60-second result timeout.
Native arm-motion cancellation, late/denied physical faults, bounded larger
fixed/random/obstacle regressions and stable v1.1.0/M2 acceptance remain OPEN.

## Separate Repair Cohort

After software tests and a clean new commit, repeat the two declared cases with
explicit --owned-execute-trajectory. Require one actual owned capability load/
ready marker, no legacy execute capability load and unchanged installed/build
capability and private-prediction fingerprints per capture. Retain all old/new
outcomes. See [capability contract](owned_execute_trajectory.md); this is isolated
sole-manager ownership, not cross-capability arbitration.
