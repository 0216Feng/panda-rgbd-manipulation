[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_source_fault_v1.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](native_source_fault_v1.zh-CN.md)

# Complete-Task Native Source Fault Protocol v1

Predeclare five serial fresh-world development captures at one clean source,
after full software regression. Each has the existing real 8 N downward wrench
on the first 30 mm probe, the unchanged 15 mm measured-lift threshold, guarded
shared candidates/hand/contact policies and the unchanged 240 s capture bound.

| Case | Source endpoint behavior | Required task / physics |
| --- | --- | --- |
| Positive control | Original authoritative endpoint | SUCCESS / SUCCESS |
| source_absent_v1 | Declared fixture node, no server | FAILED / FAILED |
| source_timeout_v1 | Real source, response held 2.5 s | FAILED / FAILED |
| source_diff_v1 | Real source copy with is_diff=true | FAILED / FAILED |
| source_acm_v1 | Real source copy with only target_cube/panda_link1 allowed | FAILED / FAILED |

One capture per case, no automatic repeats, no timeout restarts or replaced
failures. Continue after terminal failed capture checks; stop on missing
terminal evidence. Freeze source/study script/world/configuration and all three
Release executable identities. Control uses the same two native execution
executables; faults additionally use the bound read-only fixture. Compare
explicit target subsets, never claim identical entire profiles with different
target sets. Do not pool this with earlier matrices into reliability rates.

## Injection and Evidence

Only the post-strict-open rollback source read is redirected to the fixed
fixture endpoint. Other authoritative planning/readback services stay intact.
Bind an actual service request by client GID, owned request sequence, components
1023 and monotonic ordering. Fixture logs retain readiness, request, actual
ATTACHED_LIFT source and precisely mutated/late response. The fixture never
creates an Apply client or controller action. Absence retains no fabricated
submitted request. Timeout removes the owned pending request and discards the
late response. No source cache/default/retry or expanded collision permission.

Identity diagnosis: retain the first focused 22-pass/1-fail result. The client
GID API reports its request writer, while this backend's request header uses
the response reader GUID, as shown in the
[upstream request implementation](https://github.com/ros2/rmw_fastrtps/blob/jazzy/rmw_fastrtps_shared_cpp/src/rmw_request.cpp).
Record both complete identities and bind the header to the actual local
`CustomClientInfo::reader_guid_`, never a prefix/entity-byte heuristic. Pin this
optional identity adapter to rmw_fastrtps_cpp/shared 8.4.3; unknown backends are
rejected before motion. Default normal/recovery acquisition remains independent
of this optional backend-specific trace. Retain installed SDK/version hashes.

Before source acquisition require a genuinely failed physical probe, strict
successful reopening and measured stopped/open feedback. On an exact declared
source fault, retain SOURCE_REJECTED/unverified rollback and restart_required;
no rollback Apply, retreat, reapproach or new controller goal is allowed. Task
and physics remain FAILED even if the **fault capture check** passes. A handled
fault may exit cleanly only with fresh stationary/open feedback, known completed
controllers and the exact expected reason; unknown outcomes remain failures.

Independent collection requires one second of post-terminal joint feedback
with existing speed/displacement/freshness limits, ordered controller prefix
and guards, all strict terminals/endpoints, actual wrench lifecycle, and a new
post-failure read from the real authoritative service proving payload/ACM scope
still matches the pre-source attached scene. Retain source/model/candidate
sidecars, all process health and build before/after identities. This proves a
bounded snapshot/stop window, not a continuous scene lock or industrial safety.

## Run and Next Gate

```bash
python3 scripts/run_native_source_fault_study.py \
  --output-dir artifacts/runs/native_source_fault_study_NEW
```

Retain all five outcomes, full raw/normalized evidence and bilingual reports,
including any unexpected failure. Software fixtures are not physical samples.
Even a complete first matrix does not close repeated safety/physical acceptance,
Python/native input/calibration/start/scene/budget matching, clean reproduction
or the [stable v1.1.0 gates](../releases/v1.1.0-acceptance.md).

Software prerequisite at freeze: 2537 Python + 258 C++ = 2795 distinct passing
cases, no full-suite failures/skips; focused Python 127 and repaired C++ 23
pass. Preserve the initial focused C++ 22-pass/1-fail identity diagnosis and
the failed build with an incorrect SDK header name; neither is regraded.
The final successful build and installed SDK/header/library hashes are retained.
This software result does not prove the five physical captures have run.

The initial study startup at source `1f85758457579cde56da169e0c25fa74c779b764`
is retained as a preflight failure: the shared compiler-profile target allowlist
omitted the new fixture. No output directory or physical child was created.
Repair only that explicit target binding, add regression coverage, rerun the
full software suite and freeze a new source before the same unchanged matrix
in a new directory. This is not a restarted timeout or replaced capture.

Target-binding repair freeze: 2538 Python + 258 C++ = 2796 distinct cases pass;
all three actual Release compiler/object/install identities verify. C++ sources,
fault profiles, physics and thresholds are unchanged by this preflight repair.

The first completed matrix
retains five complete failures. Repair clock-aligned strict feedback and the
typed octet authority producer before a new-source repeat of the unchanged
five cases. Never reinterpret the original failed authority record as passing.

Repair protocol: acquire immutable joint packets with their original receipt,
wait only within the original 150 ms receipt bound for the actual simulation
clock, then apply the unchanged measured-state validator. Do not rewrite stamps,
accept future/stale/moving packets or extend the two-second stopped window.
Retain deferred-clock diagnostics. New authority captures require actual typed
PlanningScene/CollisionObject messages and the declared ROSIDL octet slot;
retain raw YAML, the exact one-byte binding and a scope-only integer projection.
The verifier requires this explicit new proof, not a legacy string conversion.
After full regression and clean commit, run the unchanged five cases once each
in a new repair directory. All first-matrix failures remain frozen.

Clock/octet repair freeze: 2558 Python + 265 C++ = 2823 distinct cases pass,
with no full-suite failures/skips. Preserve the focused 17-pass/1-fail assertion
using non-reflexive NaN effort equality; repair checks header/names/positions/
velocities and exact effort bytes. The frozen message is not rewritten. The
same five physical cases remain pending at this clean-source boundary.

The completed new-source repair matrix
passes all five capture checks. Fault task/physics failures remain separate
from capture success, and all original failures stay frozen. No physical
clock-deferral event was observed; deterministic sampling tests are distinct.
Matched and repeated stable acceptance remains open.
