[English](grasp_ik_prior.md) | [Simplified Chinese](grasp_ik_prior.zh-CN.md)

# Bounded Upright IK Initial Guess

`bounded_upright_ik_prior_v1` is an explicit Python development input. A historical
seven-joint configuration may replace only the second of the existing three
private IK seeds. It is not current feedback, an execution start, a joint replay
or a cached trajectory. Default execution remains unchanged.

The envelope binds the robot model hash, original candidate, joint ordering and
limits, and origin commit/task/query references. Origin references describe
provenance, not an independent guarantee of safety. The extraction helper accepts
only a successful empty-hand private IK/reverse pair and retains the original
task outcome, including FAILED. An accepted IK in a failed task is not a pick pass.

Reuse is limited to the same upright box-face candidate within 10 mm / 0.01 rad
of its stored grasp pose. Otherwise the original cold seed is used. The first
measured seed and third cold seed remain unchanged. Every resulting IK, approach,
loaded suffix and actual execution must pass the normal fresh scene, collision,
numeric, ownership and feedback checks. No prior trajectory is sent to a controller.

The guarded collector accepts `--upright-ik-prior-file PATH` only alongside the
existing controlled, one-shot, full-pose, numeric-budget and screened seed-first
configuration. The installed model hash is rechecked by the task node. Actual
private IK requests record the prior identity and seed origin for independent
readback. A declared prior that was never exercised does not demonstrate a warm
start benefit. The existing 40 s budget and three-seed bound are unchanged.

This input is not admitted to frozen qualification/cohort readers and has no
native execution parity or manipulation reliability credit. New source-bound
physical tests remain required.

The private query target remains READY_WORLD. Its authoritative source can be
READY_WORLD, or APPROACH_WORLD after the original prefix has been queued. The
reader checks matching request/event phases, queued-prefix provenance and source
validation; it does not invent a READY source for a later continuation.
