# Nominal Placement IK Seed

[English](placement_ik_seed.md) | [中文](placement_ik_seed.zh-CN.md)

The guarded Python diagnostic collector accepts `--use-nominal-placement-ik-seed`
only with its existing private loaded-reverse diagnostic configuration. The
default is off. A direct launch uses `use_nominal_placement_ik_seed:=true` alongside
the same existing guarded configuration; the node rejects it without that policy.

The option replaces only seed index 1 of the original three measured placement IK
queries. It uses the accepted nominal place IK endpoint from the same task,
selected candidate and complete successful nominal suffix. The endpoint is read
from the recorded private reverse request, not inferred from a label or loaded
from a previous experiment. Calibrated goals must remain within 10 mm / 0.05 rad
of the nominal goals to reuse the hint. If provenance is valid but either goal
is outside this envelope, the hint is discarded and slot 1 uses the original
fixed home-offset seed. The refusal records both pose deltas and the exact
nominal source; malformed or mismatched provenance still fails closed.

Only seven arm coordinates enter the new IK query. The current measured fingers,
calibrated payload, source owner and placement goal remain current. Seed zero,
seed two, the three-query bound, original computation budget, 4.5 rad transfer
limit, collision checks and full forward suffix validation remain unchanged.
No nominal state becomes an execution start and no nominal trajectory is replayed.
The independent reader verifies either the admitted nominal input or the
original slot-1 input after an envelope refusal. Neither adds a seed or a retry.

This is experimental branch-continuity work, not a physical success claim or a
new frozen qualification profile. A new source-bound full-task test is required.
