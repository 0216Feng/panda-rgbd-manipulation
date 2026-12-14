[English](carry_time_law_preview.md) | [简体中文](carry_time_law_preview.zh-CN.md)

# Matched carry time-law preview

The archived stationary-hold run's complete approved transfer was reconstructed
in the isolated read-only MoveIt service. Its trajectory digest exactly
matched the original executed command. The complete command duration was
44.283 simulated seconds; the observed pre-cancel simulation-to-wall ratio
was 0.708. These observations do not justify extending the original 60-second
wall deadline to run a slower full transfer.

A shared prefix was selected at 26.0 s of the original command, beyond the
previous 24.753 s observed drift crossing. One fresh service retime adds a
terminal stop and checks this prefix with the same attitude, collision, and
clearance requirements. It returned 1,321 sampled states with a minimum
sampled clearance of 1.845 mm. This is a new approved sampled geometry for
offline comparison, not an assertion that the stopped prefix reproduces the
previous motion dynamics or will slip at the same point.

`carry_time_stretch_preview_v1` derives 26.386 s and 31.663 s schedules from
that one response. Positions and joint names are identical. Reference
timestamps were placed on a five-nanosecond lattice (maximum change in this
capture: 1 ns); the second schedule scales those times by exactly 6/5,
velocities by 5/6, and accelerations by (5/6)^2. Normalized per-segment
position/derivative inputs agree under uniform time scaling. The small
original initial derivative is retained, not forced to zero. The terminal
velocity stays zero. No controller is connected to the preview.

For a prospective physical pair, both fresh worlds must pass measured
stationary arm/finger and attached-payload matching, live scene and original
path checks, the same hold/grip and drift monitor, and the original deadline.
Any mismatch or timeout remains a refusal, not a replacement run. Prior
simulation speed is an estimate, not a deadline guarantee. No motion
admission, slip-reduction, reliability, or stable release claim is awarded.

## Live admission-only probe

The separate `--carry-prefix-fixture-file` and `--carry-prefix-fixture-sha256`
options require the existing stationary hold diagnostic. They are disabled
by default. The held start must match the frozen arm (0.001 rad), fingers
(0.1 mm), attached transform (2 mm / 1 degree), grasp identity, world, model,
and allowed-collision entries. The arm and finger feedback must still be
fresh and stationary. The probe verifies the complete static collision scene
before and after live retiming and checks that the returned path and both
derived time laws retain the frozen digests.

This entry ends before any prefix is sent to a controller, even when admitted.
The ordinary pick-and-place verdict stays unsuccessful because the task
does not place the object. Admission and physical completion are separate
outcomes; neither the fixture nor its old state can substitute for new feedback.

Before closing, the fixture also screens the nominal lift endpoint returned by
the private collision-checked prediction for its matching fixed grasp candidate.
Other candidates' lookahead is unchanged. The returned state must agree with
the path endpoint. More than 0.005 rad in joint-space Euclidean distance from
the frozen start rejects the seed under the existing three-seed and time
budgets. This screen does not replace live admission. Stationary hold
rejections now distinguish future or stale headers, stale receipts, and
incomplete joint arrays without relaxing freshness limits.

## Bounded joint join

`--enable-carry-prefix-join` is a separate default-off diagnostic requiring
the same frozen admission fixture. If the only start mismatch is arm joints
and the Euclidean connecting edge is at most 0.005 rad, it may request one
short watched motion before stationary hold. A matched start does not move.
The service checks the original prefix attitude, collision, clearance and
joint margin; the retimed join must remain within 0.005 rad and two simulated
seconds. The attachment and endpoint must be remeasured after the owned
terminal, with endpoint error at most 0.0002 rad, before the normal hold
and unchanged 0.001 rad prefix admission. This diagnostic still does not
dispatch either frozen transfer time law.

## Guarded execution experiment

`--carry-prefix-execution-role reference` or `slower` is a separate,
default-off Gazebo diagnostic and requires the frozen fixture and watched
join policy. After live admission and a fresh dispatch check, exactly one
selected time law goes directly to the simulated Panda arm's
`FollowJointTrajectory` action. Both roles use the same controller and its
default tolerances; neither can enter the normal MoveIt transfer or retiming
path. The recorded action goal must reproduce the selected fixture digest.
The original drift limits, owned cancellation and 60-second wall-clock
deadline still apply. This ends before placement, so an action success is
not a pick-and-place success. The two worlds' preparation motion, measured
starts and observation coverage must be compared separately.

### Pose acquisition clock

Use `--loaded-transfer-pose-clock acquisition` to opt into a second bridge
that preserves Gazebo's simulation-time pose header and both entity frames.
The expected world frame is taken from the launched SDF, whose bytes must
match the admitted scene.
An out-of-window transport receipt invalidates the buffer but never counts
as an observation. A subsequent independently fresh sample may restore
coverage before the unchanged observation-gap deadline.
The watch queries hand TF at the source stamp, rejects foreign, stale or
non-monotonic evidence, and records the separate ROS and steady receipt clocks.
A receipt-time projection of the *same object sample* is recorded when its
TF is available. It is diagnostic only and cannot replace the primary sample.
The original 2 mm, 1 degree and freshness limits are unchanged. This is
Gazebo truth, not an acquisition timestamp from the RGB-D camera.

### Finger contact geometry experiment

`--finger-contact-profile flat_pad_v1` adds a symmetric `15 x 0.6 x 12 mm`
flat collision pad to each finger, with its inner face 0.35 mm inward of
the link origin. The original meshes, hand joints and surface parameters
are retained. The same profile is applied to MoveIt and Gazebo; `stock`
keeps the original descriptions. This diagnostic requires a new controlled
capture and stamped stationary hold, and refuses a frozen carry fixture.
Contact-point spread and grasp results are separate from any claim about
contact force or holding torque.

The `carry_contact_window_v4` recorder reserves up to 2048 packets and
48 MiB for the full stationary-hold interval, then closes that buffer at
the observed hold marker. Moving-action windows keep their existing caps
and post-action grace. Archived v3 windows remain readable under their
original caps; missing packets are never reconstructed.

`--enable-flat-transfer-duration-screen` is a separate default-off experiment.
It prioritizes measured placement seed 2 when available and checks each
fresh transfer in the unchanged three-branch and computation budget. A
candidate must be at most 40 simulated seconds and preserve at least the
6.731 mm reference sampled clearance before planning its whole suffix.
The final retime must reproduce the approved trajectory and limits. The
original 60-second controller deadline, pose watch and cancellation remain.
The trajectory preview is published before obtaining the fresh dispatch
sample. A pre-send refusal is recorded separately from a transport attempt
and does not imply that the controller received a goal.
An evidenced duration or clearance rejection yields once to the executor
before rechecking the same held state for the next branch. This does not
reset the original computation budget or permit stale feedback.
During acquisition-clock stationary holds, the same joint message can wait
up to 50 ms for `/clock` if its header leads by at most 20 ms. Neither clock
is rewritten. All original freshness, stationarity, movement, and observation
gap checks still apply; waiting does not restart the hold timer.

`--private-bounded-joint-clearance-screen` is an additional default-off
option for the bounded flat-pad experiment. The existing joint-space
validity checks remain in force, and search states must also pass the
same effective-ACM world distance metric used before execution. Exact
state results are cached only inside the immutable request-local scene;
distance queries are bounded by the original planning deadline and a
16,384-query cap. Final retiming, clearance, duration and motion admission
checks are still independent.
Within that same request, the search may compare up to three exact routes
using the sum of per-edge synchronized joint travel-time estimates. The
estimate ranks the routes; the actual time law is still checked separately.

The separate `--transfer-geometric-hint-file` and
`--transfer-geometric-hint-sha256` options accept a bounded position-only
proposal for the guarded flat-pad duration experiment. A new measured
placement seed and private plan are still required. The scene/model/candidate
identity must match, and neither endpoint may move by more than 0.005 rad
in joint-space distance. Only the endpoint neighborhoods are blended.
The proposal has no time law and must pass live retiming and whole-suffix
validation before it can be considered for dispatch.
For screened transfers, the existing 150 ms dispatch preflight waits for
fresh measured joints before sampling the payload pose. The same prepared
trajectory and approval are carried through that callback without repeating
full-trajectory serialization after sampling.

`--enable-flat-transfer-time-stretch` adds a separate default-off 21/20
uniform timing contrast for this screened transfer only. Joint positions
stay unchanged and derivatives are scaled against a nanosecond-aligned
reference, with at most 10 ns of reference rounding. The transformed
duration must still meet the 40 simulated second limit; dispatch requires
the matching schedule hash and the original watch and wall deadline.

`--enable-geometric-hint-lift-screen` optionally uses the position-only hint
to screen the fixed grasp's nominal, collision-checked lift before closing.
The predicted arm endpoint must be within 0.005 rad of the hint start. An
incompatible branch can consume the next of the original three grasp seeds,
without resetting their budget. The actual measured hint and motion admission
still run separately.

### Fresh-world lift-screen check

On `e60e69ec`, one new RGB-D input and one fresh Gazebo task passed the
independent physical placement, measured home and strict shutdown checks
after 778 focused software tests. Placement error was 0.510 mm, peak transfer
rotation was 0.467 degrees, and task wall time was 220.71 s. The screen
admitted seed 1 at 0.003278 rad. Seed 0 had already failed the existing reverse
path joint-margin check, so this run did not cover live rejection by the new
screen and does not demonstrate a success-rate gain. The earlier three-world
result (2/3) remains separate, with the uncommanded transfer counted as a failure.

The earlier two successful repeats spent 150.20-152.12 s waiting for arm
actions and 8.10-8.20 s waiting for hand actions. Another 30.10-31.40 s fell
within the computation budget and 24.24-24.69 s outside that ledger. These are
separate wall-clock intervals; the full budget time is not OMPL solver time.
The readbacks are retained locally under Git notes `carry-flat-hint-lift-screen`
and `carry-flat-wall-accounting`. Neither result closes a stable release gate.

A separate three-world repeat at `7405da07` passed 3/3 with fresh RGB-D
inputs, no replacements, independent placement/home, and clean shutdown.
One task rejected seed 0 at 0.286018 rad, then selected seed 1 at 0.000872 rad
and completed. The other two did not exercise the new rejection. Placement
error was 0.510-1.001 mm and median wall time was 220.64 s. The earlier 2/3
cohort and the single smoke remain separate; this is not a reliability estimate.
Local evidence: `carry-flat-hint-lift-screen-repeat`.

### Offline descent timing comparison

On three archived successes, the sampled joint-travel lower bounds at the
original velocity caps were about 27.4 simulated seconds for transfer and
25.9 for descent. A fixed-pose descent proposal reallocates joint motion to
minimize the largest velocity-limit-normalized component. In a retiming-only
replay using the admitted static scene and recorded attachment and collision
permissions, all six segments passed sampled collision and independent
forward-kinematics checks. The proposal took 28.29 simulated seconds versus
33.71 for a reconstructed least-squares control and 33.83 for the recorded
reference. Minimum sampled clearance was 42.33 mm; the largest sampled
position deviation from the desired line was 5.33 micrometers.

The proposal ends about 0.277 rad from the recorded final arm configuration
despite reaching the same tool pose. Release, retreat, home, and physical
contact still need validation from this new configuration. No trajectory was
dispatched and no default or release threshold changed. Local evidence:
`carry-flat-descent-minimax-replay`.

### Offline release suffix

The original planner and retimer produced a retreat and home route from all
three descent endpoints. The direct minimax-endpoint return had only 1.15 mm
of sampled finger-to-obstacle clearance. The preferred diagnostic candidate
instead reverses the final 20 mm of the descent geometry to withdraw upward,
then connects to the reference retreat endpoint and retimes the reference home
geometry from that exact joint state. Its maximum lateral motion over the
first 20 mm of rise was 2.4 micrometers, versus 4.79 mm for a direct joint
connection. Its withdrawal length was 1.063 rad under the original 1.5 rad
limit; sampled withdrawal and home clearances were 9.04 and 42.68 mm.

Descent, withdrawal, and home together retimed to 46.37 simulated seconds
versus 50.24 for the archived descent and reference suffix. This excludes
release/contact checks and is not a wall-clock or physical gain. The selected
anchor was 9.72 mm and 0.0382 rad from the retreat goal, close to the original
10 mm and 0.04 rad bounds. A fresh measured run must revalidate the pose,
release/contact, retreat, and home; no archived command is approved for reuse.
Local evidence: `carry-flat-descent-release-suffix`.

### Read-only velocity-limited descent service

`/evaluate_velocity_limited_descent` uses the existing
`EvaluatePayloadPrediction` interface without changing `/evaluate_payload_prediction`.
It accepts one 5-25 mm downward Panda hand segment in an attached payload
scene. It recomputes from the supplied state and uses MoveIt's Jacobian and
joint velocity limits to minimize peak normalized joint motion in the
one-dimensional null space. It rejects rank loss, excessive joint steps,
collision, or deviation from the requested pose segment after timing.
This service has no execution path and is not selected by the default task.

At `8c1f5398`, the isolated ROS service replay recomputed all six segments
from the same recorded initial state and attached scene, chaining each
branch's own endpoint. Legacy and velocity-limited results retimed to 33.83
and 28.29 simulated seconds; minimum sampled clearances were 41.63 and
42.33 mm respectively. Both passed independent FK readback. Wrong phase,
upward motion, and an injected start-state obstacle were rejected without
returning trajectories. All 425 C++ cases passed (27 CTest wrappers are not
additional cases). Evidence is retained locally under
`velocity-limited-descent-service`; no new physical or stable release gate
was exercised.

The separate `--enable-velocity-limited-descent` smoke option is default-off.
It requires the guarded six-stage Gazebo task with the geometric hint,
tactile release and return home. The measured-transfer lookahead uses the
new solver before transfer admission. Execution then requests each descent
from fresh stationary feedback and binds the result to the existing retiming
and controller gates. A fresh feedback check before descent dispatch limits
start drift to 0.005 rad. Retreat and home are replanned as usual, with a
separate 5 mm sampled clearance floor for this experiment. No archived
withdrawal trajectory is sent and no stable acceptance threshold is changed.

At `b1749ce9`, one new RGB-D input and fresh Gazebo world passed the
full task. All six measured descent commands matched their service approval;
tactile release, upright placement, independent home and strict shutdown
passed. Descent commanded 28.29 simulated seconds and occupied 36.95 seconds
of arm-action wall time; total task time was 204.26 seconds. Retreat and home
sampled clearances were 9.04 and 34.57 mm. Placement error was 0.509 mm.
The earlier three-world run without this option had median descent and task
wall times of 44.70 and 220.64 seconds respectively. This is a descriptive
cross-run comparison, not a matched estimate or a passed release gate.
786 focused Python cases passed; raw evidence and the startup-only refusal
are retained locally in `velocity-limited-descent-live`.

### Counterbalanced paired check

At `e4815340`, two fresh RGB-D snapshots were each used for independent
control and enabled worlds, with opposite execution order across pairs.
Effective task configurations and world bytes matched except for the option.
Control passed 2/2; enabled passed 0/2, leaving no complete timing pair.
In pair 1 both executed all six descent commands (44.26 versus 36.60 seconds
of controller wall time), but enabled return home was not sent because the
path had 0.210 mm sampled clearance, below 5 mm. In pair 2 the fixed grasp
had passed its nominal suffix, but another nominal candidate stopped the
prevalidation before any arm command or measured descent. Neither failure
was replaced. Local evidence: `velocity-limited-descent-paired`.

The follow-up limits planning for the fixed hint to its declared candidate
while retaining all 24 inventory and geometry decisions. A valid but unsent
home plan below the experiment floor can use the existing bounded home
replanning counter and original computation budget. The refusal remains
audited and does not count as a controller wait. These changes require a
fresh physical rerun; 995 focused Python cases passed. The paired failures
and all release gates remain open.

At `64a80f80`, one fresh RGB-D/Gazebo task passed physical placement,
tactile release, independent home, and strict shutdown in 208.53 seconds.
The Ubuntu readback confirmed 24 retained candidate rows, four geometrically
eligible grasps and only the fixed yaw-zero grasp admitted to planning.
The first home command had 16.28 mm sampled clearance; the live retry did
not trigger. In an isolated read-only ROS replay, the same current refusal
logic accepted a 42.678 mm control and typed a 1.151 mm retimed candidate as
an unsent clearance refusal. No retry callback, controller or physical task
was executed in the replay. Local evidence: `velocity-limited-descent-recovery-live`
and `velocity-limited-descent-recovery-readonly`. This is neither matched
timing evidence nor physical retry coverage.

### Paired check after the recovery changes

At `1e05fbd3`, both control tasks and both limited tasks passed using two
new shared RGB-D inputs, fresh worlds and counterbalanced order. Independent
readback matched effective configuration except for the option, world bytes,
and grasp/placement branch labels within each pair. Controller-active descent
was 44.75 versus 36.68 s and 44.96 versus 37.16 s; total task times were
214.99 versus 204.27 s and 221.40 versus 203.48 s. The two paired reductions
had medians of 7.94 s for descent and 14.32 s for the full task.

Neither limited task triggered the home replan. The earlier failed pair
cohort remains separate. Two pairs at one layout do not establish general
reliability or release qualification. Loaded transfer alone still occupied
about 53 s in both limited tasks. Local evidence:
`velocity-limited-descent-repaired-paired`.

### Transfer redundancy experiment

Four measured transfers in the repaired paired cohort spent 52.52-53.11 s
in the arm action. At the original velocity limits their recorded endpoints
alone require at least 25.72-25.76 simulated seconds. The seventh arm degree
of freedom was used to shift joint posture while preserving sampled hand
poses. Six initial profiles were rejected for joint steps or pose convergence.
Of six later-onset profiles, two passed the unchanged orientation, sampled
clearance, and 40 simulated second timing screen. The fastest reduced
stretched transfer time from 38.78 to 38.31 simulated seconds, with the same
6.972 mm minimum sampled clearance. Freshly replanned descent from its new
endpoint took 29.44 rather than 28.29 simulated seconds. Transfer plus descent
therefore increased from 67.07 to 67.76 simulated seconds. No candidate was
adopted or executed; release and home from the new endpoint were not tested.

The same four physical traces show the peak relative payload angle (about
0.467 degrees) in the last 2% of the accepted acquisition sample span. This
is an observation on the current time law, not evidence that earlier motion
can be accelerated or that another time law is safe. Local evidence:
`carry-flat-nullspace-transfer`. No release gate changes.

### Terminal time-law and spline check

Reconstructing the controller's [quintic interpolation](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html)
from the recorded position, velocity and acceleration knots exposed a
gap between knot checks and interval behavior. The uniform 5% slowdown
passed the configured phase velocity bound but exceeded the phase
acceleration bound by at least 28.4% in offline interpolation. All three
terminal-only schedules failed the unchanged interpolated limits. These
are modeled command bounds, not measured hardware accelerations.

With fixed joint positions and a modest base timing margin, a constrained
projection of spline derivatives met the original velocity/acceleration
limits and the configured jerk bounds. Two earlier projection settings
were infeasible at joint 2 and remain recorded. The accepted offline
candidate ran 38.24 versus 38.78 simulated seconds and changed the joint
curve by at most 3.75 microradians at matched segment fractions. The original
scene and attitude constraints were checked at 3,695 spline samples per
profile, with the same 6.972 mm minimum sampled clearance. This is sampled
collision evidence only. No Gazebo action was sent, no default changed, and
no new time law is approved for release. Local evidence:
`carry-flat-terminal-time-law`.

The read-only `/verify_transfer_spline` endpoint reuses the existing retiming
message without retiming the input. It uses the installed Panda model's
phase-scaled velocity/acceleration bounds and configured jerk limits, verifies
the quintic envelopes, and checks knots and midpoints in the authoritative
loaded scene. The client requires the exact returned command hash and the
original duration and clearance floors. The endpoint itself does not dispatch
a command; ordinary execution is unchanged.

At `783ff315`, the isolated ROS service accepted the projected command with
identical message fields and canonical digest, checked 3,695 scene samples,
and reported 6.972 mm minimum sampled clearance. The old uniform slowdown
was rejected on joint 2 acceleration before any scene query. Wrong phase,
a mismatched source start and a mutated reply were also rejected. The first
test's raw transport-byte comparison failed despite equal decoded fields;
both captures remain archived. The canonical rerun passed after retaining
that distinction. All 431 unique C++ cases and 1,021 focused Python cases
passed. Local evidence: `carry-flat-transfer-spline-guard`. No command or
new physical task was executed.

The default-off `--enable-flat-transfer-spline-projection` option connects
the projection to the guarded measured Gazebo pick. It cannot be combined
with uniform stretch. A subprocess with a wall deadline of at most six
seconds projects the current transfer's derivatives within the original
task budget. The first spline verdict is required before accepting the
remaining suffix. Before dispatch, the fresh retime must match the
projection's reference digest; the unchanged candidate must then pass the
guard in the current attached scene again. Both verdicts bind the command
digest and retain the original duration and clearance floors.

At `4a352a5f`, one fresh RGB-D/Gazebo task completed with the projected
schedule. The recorded worker and both guard calls used the same budget,
which finished with 6.31 s remaining. Each guard checked 3,697 samples
and reported 6.974 mm sampled clearance; both hashes matched the controller
command. Transfer took 38.26 simulated seconds and 50.96 s of controller
wall time. Peak measured relative rotation and translation were 0.156
degrees and 0.111 mm. The 203.77 s task passed tactile release, upright
placement (0.831 mm error), independent home and strict shutdown. The 1,028
focused Python cases also passed. This is a single physical observation,
not paired timing or release evidence. Local evidence:
`carry-flat-projected-transfer-live`.

At `db78ac13`, a counterbalanced same-snapshot comparison passed 2/2 with
uniform stretch but 0/2 with the original single-profile projection. Both
projected tasks stopped at joint 2 infeasibility, before dispatch, with more
than 21 s left in the original computation budget. No complete timing pair
was available. Local evidence: `carry-flat-projected-transfer-paired`.

Read-only replay reconstructed both rejected geometric input digests and
reproduced the infeasibility at 2.5% base stretch. The first passing guarded
profiles were 3.5% and 4.5%, respectively, yielding 38.65 and 39.04 simulated
seconds. The bounded worker now selects the first feasible profile in that
order, retries only on explicit infeasibility, and records each attempt.
The six-second wall bound, 40 simulated second transfer limit and both
spline guards are unchanged. The installed worker reproduced the accepted
digests in 2.63 and 2.79 s; 1,033 focused Python cases passed. The alternate
profiles have no new physical execution evidence and the failed pairs are
not regraded.

Two fresh worlds at `cea5a916` were refused before sending any transfer.
The first selected the 3.5% fallback after 2.5% infeasibility but had stale
joint feedback after the second spline check. The second had a stale payload
sample after the first spline check. These are distinct from the earlier
projection infeasibility. The follow-up retains both guard records and waits
up to 150 ms for newly fresh feedback within the original task budget. Only
well-formed stale feedback or a waitable joint-clock edge may wait; measured
drift, malformed evidence and deadline expiry still reject. The normal
dispatch preflight and freshness limits are unchanged. 1,078 focused Python
cases passed. Local evidence: `carry-flat-projection-portfolio-live`.

At `e37d8d52`, a new world selected 4.5% after both earlier profiles
reported infeasibility. Both post-guard waits acquired fresh payload
feedback after about 6.49 and 6.35 ms. The later dispatch preflight then
refused a newly stale payload sample; no transfer command was sent, and
strict cleanup passed. The follow-up allows that same typed, well-formed
stale payload evidence to wait inside the existing projected dispatch
window. It does not change the window, freshness threshold or ordinary
dispatch behavior. All 1,082 focused Python cases passed; physical dispatch
coverage is still pending. Local evidence: `carry-flat-spline-anchor-wait-live`
and `carry-flat-spline-dispatch-wait-check`.

At `5d112ca7`, one fresh world completed the 4.5% fallback after both
earlier profiles were infeasible. The second post-guard wait recovered
fresh joint feedback in 6.41 ms; the final dispatch preflight's first
payload sample was fresh, so its new stale-payload branch was not exercised.
Both spline verdicts bound the executed command. Transfer took 39.00
simulated seconds and 53.51 s of action wall time; sampled clearance was
6.974 mm. Peak relative payload rotation and translation were 0.00483
degrees and 0.110 mm. Upright placement, release, independent home and strict
shutdown passed in 214.40 s. This is positive physical fallback evidence,
not a matched timing result or stable gate. Local evidence:
`carry-flat-spline-dispatch-wait-live`.
