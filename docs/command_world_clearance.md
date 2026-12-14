[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](command_world_clearance.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](command_world_clearance.zh-CN.md)

# Command World Clearance

The source-bound qualification
verifies complete functional command metrics, but retains Python/Gazebo shutdown
FAILED. Larger cohort readiness is not passed; no replacement run is claimed.

phase_world_clearance_v1 is explicit/default-off. It measures each actual arm
command on the same finite grid already used by its bounds/collision audit.
Native uses existing per-joint .01 rad subdivisions; Python's retiming service
uses existing .02 joint-distance subdivisions. Do not call these grids identical.

Use FCL signed robot-to-world distance under the effective phase ACM and active
panda_arm group, including eligible attached bodies. Plane-only objects are
removed from a private distance snapshot because the installed GJK path cannot
measure them; the existing actual-shape plane projection still measures every
eligible plane. Original scene, padding/scale, contact permissions, path, retiming
and controller goals are unchanged. Self collision remains separately checked
by the original whole-state binary audit; this is not signed self clearance.

Require a finite named closest robot-body/world-object pair at every audited
sample. Reject missing distance, max-double sentinel, penetration below -1e-9 m,
more than 4096 samples or exhausted wall allowance. The 1e-9 allowance is numeric
roundoff only and never overrides binary collision rejection. Distance processing
uses at most six seconds, clipped to native remaining computation allowance or
the Python service's original remaining six-second deadline. No fresh task budget.

Record minimum distance, sample index/count, body pair, phase, sampling rule and
wall time. Native history survives recovery and binds all node-owned arm sends;
Python binds each commanded retiming event to its exact validated sample count.
Default none does not synthesize a zero-valued distance. Intentional ACM contacts
are excluded by definition; the metric is not unmasked physical clearance,
continuous collision/contact proof, a force sensor or hardware safety certificate.

Before larger cohorts, declare two new serial fresh worlds on a clean tested
source: native normal pick, Python normal pick, explicitly enabling command
clearance plus existing guarded numeric/budget/geometry/contact/FK/retiming/owned
execution/home/trace/rotation/strict-cleanup policies and the same controlled RGB-D
input. Retain every failure; no replacements. Missing terminal, Stop, cleanup or
changed runtime identity stops qualification. Larger cohort execution remains
gated on finite complete per-command evidence and unchanged physical criteria.
