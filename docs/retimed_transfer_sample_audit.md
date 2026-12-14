[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](retimed_transfer_sample_audit.md) [![Simplified Chinese](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](retimed_transfer_sample_audit.zh-CN.md)

# Retimed transfer sample audit

Final shared arm retiming validates one state per run of identical consecutive
full-model positions. The robot and attached geometry are fixed to the same
scene snapshot throughout that audit. The original 0.02 joint-distance
interpolation, time law, 4,096 evaluation limit, six-second wall limit, and
bounds, collision, path-constraint and clearance checks are unchanged. The
wall deadline is still checked on duplicate samples. Nonconsecutive repeats
and any positions that compare unequal are still checked.

The frozen request comes from a failed loaded transfer on `2f96450`.
The scene is reconstructed from recorded admission geometry, transfer-phase
ownership and allowed collisions, and measured joint feedback. Both installed
servers receive the same scene and request in an isolated ROS graph:

| Server | Result | Validation samples | Returned waypoints |
| --- | --- | ---: | ---: |
| Original | Evaluation budget exceeded | 4,097 (including the refused sample) | 0 |
| Deduplicated | Valid | 2,415 | 2,409 |

The new response confirms the loaded orientation check and a minimum sampled
arm-to-world clearance of 1.337 mm between `panda_hand` and
`static_auxiliary_obstacle`. Both service processes exit cleanly. No controller
is started in this replay. This is discrete, reconstructed-scene evidence,
not continuous collision proof, fresh physics, or stable release acceptance.
