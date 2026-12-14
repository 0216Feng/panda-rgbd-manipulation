[English](prediction_ik_diagnostics.md) | [简体中文](prediction_ik_diagnostics.zh-CN.md)

# Single-Goal IK Rejection Observations

Related: [read-only loaded endpoint survey](endpoint_survey.md).

The private prediction service records single-goal IK validity callbacks separately from
Cartesian callbacks. `single_goal_ik_validity_observation_v1` retains callback counts,
bound/collision rejections and the first rejected collision's seven arm joints and body
pair. Failure to retrieve contact details stays explicit; it does not accept the state.

Availability begins immediately before `setFromIK`. Zero callbacks means no candidate
reached that callback, not that the target is globally unreachable. A collision pair
describes one candidate, not every IK branch. Passing callbacks do not prove a complete
path, physical grasp, loaded transport or placement.

The original validity predicates, 0.2-second IK timeout, three seeds, 4096-check bound,
six-second service deadline, phase permissions and task budget remain unchanged. The
first contact lookup is read-only, bounded to one pair, and consumes the existing deadline.
No second IK or scene writer is introduced. Python records the typed response and independently
replays its counts, mode, finite joints and validation labels. Existing archived events
without this new observation remain readable; they do not gain invented observations.

This follows a closed seed-first diagnostic: two seeds passed initialization and complete
forward approach, but all six loaded placement endpoint IK calls failed; no arm or hand
commands were sent. The old task remains failed. This telemetry alone is not a physical
fix or v1.1 stable acceptance.
