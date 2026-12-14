[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_start_scene_admission.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](shared_start_scene_admission.zh-CN.md)

# Shared Initial State and Active Scene Admission

Opt-in policy: `shared_start_scene_admission_v1`. Default is `none`.
The shared ROS service `/shared_start_scene_admission` reads actual model
parameters from `/move_group/get_parameters`, all ten component flags (1023)
from `/get_planning_scene`, and a unique real `/joint_states` publisher.
It has no planning-scene writer or controller/action client.

Before either task's first plan/controller command or target insertion:

- Require the actual URDF/SRDF strings to equal the configured model parameters.
- Require nine complete, finite, stationary measured joints. Header and receipt
  age remain at most 0.5 s; zero/future/stale feedback fails closed. Both consumers
  recheck real ROS/steady-clock ages and measured position continuity after RPC.
- Admit the declared initial arm home within 0.0005 rad per arm joint and
  0.00005 m per finger of the initial 0.04 m position. Retain actual values,
  velocities, original publication stamps and monotonic receipt evidence.
  Do not replace them with home or a frozen state.
- Require a full non-diff authoritative scene and agreement with measured joints.
  Check the entire SDF static collision-object inventory before target insertion,
  box/plane dimensions and composed transforms in base coordinates (1e-8 m
  numeric tolerance), all ACM entries/defaults against SRDF/mounting permissions,
  unmodified collision padding/scales, and no attached bodies, unaccounted octomap
  or unsupported floating joints. Unsupported geometry fails closed.
- Preserve raw full ROS YAML and unrounded canonical static geometry/ACM/padding
  signatures. Read-only replay performs only the documented ROSIDL one-byte octet
  projection and binds both summaries to their original messages.

The shared service has one 2 s wall budget across model/scene reads and validation;
late requests are removed. Consumers allow 2.1 s for its response. Native service
availability wait is bounded at 2 s. Existing overall task budgets are unchanged.
This does not assert DDS response-GUID authentication; `source_rpc_identity_verified`
is explicitly false. Existing recovery-source RPC fault coverage remains separate.

## Predeclared Development Controls

After complete regression, build confirmation and a clean source commit, execute
exactly one Python and one native control in fresh worlds under
`artifacts/runs/shared_start_scene_admission_20261007/captures/`.
Both use `--start-scene-admission-policy shared_start_scene_admission_v1`, shared
nominal geometry/hand/contact policies and measured recovery without injected
disturbance. Reuse snapshot
`afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519`
from the historical source acquisition.
Do not recapture, restamp, replace or restart attempts. Python/native bounds remain
300/240 s. Execute both after terminal outcomes, preserving failures; missing
task terminal evidence stops the matrix.

Require complete physics/home/clean-exit results and replayed admission records.
Then compare exact unrounded static signatures and URDF/SRDF/world fingerprints;
report real pairwise joint deltas with limits of 0.001 rad/0.0001 m (twice the
individual admission envelopes), not literal measured-state equality.
Software prerequisite: 2662 Python + 272 C++ = 2934 distinct passing cases.
Sixty-six focused cases and fifteen CTest wrappers are not additional tests.

An NTFS-generated dependency timestamp warning and the initial direct build/install
byte-comparison failure remain in local software evidence. Subsequent build
confirmation is warning-free and a separate build copy, normalized using the
existing RPATH-removal script, equals the installation byte-for-byte. Originals
were not modified for this comparison.

This is not formal matched-framework acceptance or a repeated reliability cohort.
Payload calibration, arm timing and search/recovery budgets still differ. Mesh
resource binding uses existing model/build manifests; this service's parameter
read is not a separate mesh-file audit. Stable v1.1.0/M2 gates remain OPEN.

## First Integration Outcome

Both complete captures failed.
Python task/physics/home passed but JSON tuple/list replay did not; native was
rejected before initial joint feedback and issued no controller commands.
Preserve failures; repair representation and bounded startup readiness at a
new source. Target-insertion scope here is the authoritative active scene,
not native private task construction. This matrix does not close matching gates.

## Repair Control Declaration

After a clean repair commit, run one new Python and one new native control under
`artifacts/runs/shared_start_scene_admission_repair_20261007/captures/`, with the
same immutable historical input, strict shared policies and 300/240 s bounds.
Preserve both first failures and execute each new attempt once; do not recapture
the source or restart attempts. Other matching variables remain unaligned.

Canonical ACM defaults and padding/scale records now use JSON-closed arrays,
including nonempty real message fields. Native waits for the existing bounded
measured-state readiness gate before the shared request. The shared service waits
for fresh actual feedback inside the same 2 s budget and uses a separate serialized
callback group so the node's real simulation clock can keep updating. No freshness,
position, velocity, scene or budget limit changes. Software prerequisite is now
2664 Python + 272 C++ = 2936 distinct passing cases; 68 focused cases are not extra.

Repair integration
preserves two more failed complete captures: shared-service raw replay now passes,
but Python placement topples and native exact SRDF-byte admission rejects.
Parsed SRDF elements agree; configuration generation must be aligned without
relaxing fingerprint or physical gates. Formal comparison remains OPEN.

Next [model-aligned pose-trace controls](physical_pose_trace.md) keep the exact
SRDF fingerprint guard, use the same configuration source as active MoveIt in
guarded native mode, and add independent receipt-time physical diagnostics.
These controls do not regrade the previous failed cohorts.

The model-aligned integration
passes complete Python/native controls and initial admission comparison. This
closes only the initial model/state/static-scene prerequisite, not full matching,
reliability or stable acceptance. Transient carrying tilt remains a diagnostic concern.
