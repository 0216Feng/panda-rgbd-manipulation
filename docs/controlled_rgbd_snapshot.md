[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](controlled_rgbd_snapshot.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](controlled_rgbd_snapshot.zh-CN.md)

# Controlled RGB-D Target Snapshot

Opt-in experimental input alignment, not a fresh vision replay or completed
framework comparison. Default live-perception behavior is unchanged. Capture
ten stable real `PoseStamped` observations in a fresh static Gazebo world with
the actual RGB-D estimator and **no manipulation task/action client**. Retain
raw RGB/point-cloud data digests, their distinct acquisition stamps, original
pose-publication headers, unique publisher identity, calibration/world/source
bindings and clean launch shutdown. Image/point digests bind received sensor
bytes; this protocol does not claim full image/point payload archival.

The existing estimator stamps its derived pose at publication, not acquisition.
New optional lineage records both; do not call the publication header an image
acquisition time. The selected original observation and all ten samples remain
inside a SHA-256 canonical envelope. No Gazebo target truth is substituted for
the RGB-D target input. Planning keeps the existing upright-box orientation
prior, not visual 6D orientation.

Both frameworks explicitly adopt that same frozen numeric planning target.
The snapshot is not republished as a current PoseStamped, nor given a new
acquisition header. Consumer metadata states `input_is_fresh_detection=false`;
native `detected_center_verified` is false for adoption and its effective source
is controlled snapshot, not live RGB-D. Before first execution both retain
fresh live detection/publication headers and the existing 0.5 s age / 5 mm
drift guards. Missing/stale/future/live movement prevents execution. This is
a static-world controlled input derived from perception, not native real-time
vision validation. Recovery admission provenance remains separately disclosed.

## Predeclared Three-Capture Integration

After full regression and a clean commit, run one non-manipulation source
acquisition (120 s bound) in a new directory. Preserve failure without restarting.
Only after a passing complete source/clean-exit verdict, pass its immutable
snapshot file to one complete Python and one complete native RGB-D control,
serially in fresh worlds, with shared nominal geometry/hand/contact policies,
measured-probe recovery and no injected disturbance. Existing bounds remain
Python 300 s/native 240 s. Run both controls even after a terminal failed verdict;
stop on missing source or terminal evidence, never replace timed-out captures.

```bash
python3 scripts/capture_controlled_rgbd_snapshot.py \
  --output-dir artifacts/runs/controlled_input_NEW/source
```

Consumer smoke commands accept `--controlled-target-snapshot-file` pointing to
that source's `snapshot.json`, plus `--task-geometry-policy shared_nominal_geometry_v1`
and the existing guarded shared policies. Check exact snapshot/target equality,
received provenance, live drift/freshness, independent physical/home and all
owned process exits. Native public target vectors are rounded to nine places;
verify the explicit full snapshot and its exact parameter adoption, not an
epsilon pretending rounded values were equal raw perception packets.

These controls do not align measured start/active scene snapshots, post-grasp
Gazebo calibration versus nominal attachment, arm timing/search budgets or
planning/recovery orchestration. Keep comparison/ranking false until those
required variables are aligned or interpreted explicitly. Repeated formal
physical/safety acceptance and all [v1.1.0 gates](releases/v1.1.0-acceptance.md)
remain OPEN; prior failures stay frozen and no stable release is promoted.

Software prerequisite at freeze: 2620 Python + 268 C++ = 2888 distinct cases
pass, no full-suite failures/skips. Preserve the first focused 113-pass/2-fail
legacy test-double result; an absent optional snapshot attribute now follows
the unchanged live default, while unsolicited controlled metadata is rejected.
Fifteen CTest wrappers are not additional tests. Acquisition/consumer physical
captures remain pending at this clean-source boundary.

## First Integration Outcome

The preserved first matrix
contains a successful source acquisition and native consumer, but a Python
300 s timeout with no task terminal. The Python generator lacked simulation
time and rejected live headers. Repair at a new source boundary; preserve all
three original captures and reuse the immutable source snapshot without a new
acquisition. New Python/native bounds remain 300/240 s. This is not a completed
matched comparison or stable acceptance.

## Clock Repair Capture Declaration

After the clean repair commit and passing full regression, run exactly one
Python consumer and one native consumer in fresh worlds under
`artifacts/runs/controlled_rgbd_clock_repair_20261007/captures/`.
Reuse the first source's immutable snapshot identity shown in the archive;
do not recapture it. Keep shared nominal geometry, shared hand execution,
guarded payload contacts and measured lift recovery enabled, without injected
disturbance. Retain the 300 s Python and 240 s native bounds, original 0.5 s
live freshness and 5 mm drift limits, independent physics/home checks and
clean shutdown requirements. Execute both once after a terminal outcome;
missing terminal evidence stops the matrix, never restarts an attempt.

Only the controlled Python generator now uses simulation time. Empty snapshot
configuration retains the previous default. Two launch-expression regression
cases check both settings; full software prerequisite is 2622 Python plus
268 C++ = 2890 distinct passing cases. The first test harness import failure
(workspace setup omitted) is preserved separately from task evidence.
Any passed consumers close only this input-adoption prerequisite; other
matching variables and formal acceptance remain OPEN.

The clock-repair controls
now both pass complete physical/home/clean-exit checks and exact snapshot adoption.
They reuse the historical acquisition without restamping or recapturing it.
This closes the shared input-adoption prerequisite only, not other matching or
formal release gates.
