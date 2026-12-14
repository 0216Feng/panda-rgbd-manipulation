[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# TCP and Placement Branch Diagnostics

Retained development cohorts, not a controlled algorithm comparison or stable
acceptance. Every attempt remains in its original CSV/JSONL with configuration
and source-file fingerprints. Directory names describe pitch settings, not
necessarily the obstacle family; consult the configuration and each trial.

| Cohort | Full plan success | Git source | Purpose |
| --- | ---: | --- | --- |
| `negative_pitch20` | 0/1 | `f6fbeed` | Original TCP, -20 degree pitch; failure retained |
| `positive_pitch20` | 0/1 | `f6fbeed` | Original TCP, +20 degree pitch; failure retained |
| `tcp115_negative_pitch20` | 1/1 | `745a76a` | Explicit 0.115 m grasp height, -20 degree pitch |
| `tcp115_three_scenarios` | 3/3 | `141ef71` | Center, positive Y and negative Y; virtual hand state |
| `tcp115_positive_jitter` | 3/3 | `141ef71` | Seeded positive Y target-position jitter |

These are full-pipeline **planning-only** runs, with no physical grasp proof.
The last two cohorts carry the explicit virtual state into reverse placement
planning. Some selected approach clearances are approximately 3 mm; passing
collision checks does not establish a useful safety margin. Sources and inputs
changed between cohorts, so rates are not pooled and no causal reliability gain
is claimed. Physical probes and subsequent measured-clearance gates are retained
separately in [the clearance checkpoint](../m2_clearance_gate_20261001/README.md).

Source bindings are independently checked against Git blobs in that checkpoint's
`source_bindings.json`. Earlier release tags remain unchanged.
