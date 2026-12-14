[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_recovery_source_rpc.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](native_recovery_source_rpc.zh-CN.md)

# Native Recovery Source RPC Boundary

Development prerequisite, not a formal fault cohort. The native rollback path
now shares its actual read-only `GetPlanningScene` acquisition with transport
tests. It is called only after strict physical recovery opening and measured
endpoint verification, before private rollback construction or Apply. Production
still reads `/get_planning_scene`; tests use uniquely named controlled ROS
services, not a substituted production world or a physical fault result.

The existing two-second service/request deadline, 2.05 s transport bound,
component mask 1023, complete nine-joint robot-model validation and exact
payload/ACM scope comparison remain unchanged. Timeout removes the owned
pending request and discards its late response; no last-good source cache,
retry, default scene, added collision permission, Apply or controller goal is
provided by this boundary. Historical full-task failures remain failures.

## Component Matrix

Eight cases use actual ROS/DDS service requests with a synthetic attached-object
robot model: complete positive response; absent service; late malformed response
followed by a new valid read; diff scene; nonfinite joint; duplicate joint;
incorrect attached collision policy; different robot model with caller-source
immutability. Late/new reads require distinct futures and request counts; all
served requests retain component mask 1023. The fixture does not represent a
Gazebo task, actual Panda collision geometry or industrial safety certification.

Run full Python/C++ regression, retaining build/test failures, then freeze a
clean source commit. Predeclare one fresh-world real 8 N positive recovery
capture under the unchanged 240 s limit in a new directory, to check that this
shared transport extraction still supports the actual native rollback path.
Keep its build/source/scene/controller/physical/home/shutdown evidence separate
from the earlier normal/8 N/16 N repair matrix. No repeats or timeout restarts.

## Required Follow-up

Component rejection is not complete manipulation fault acceptance. Next add
stage-bound runtime service-fault injection during the real post-open source
read, independent stop feedback and proof of no subsequent rollback Apply,
retreat, grasp or controller goal after failed acquisition. Preserve explained
FAILED task/physics separately from a passing fail-closed capture check. Freeze
each fault's service response/deadline, scope, sample count and source before
that new matrix. Matched/repeated cohorts, clean reproduction and all
[v1.1.0 gates](releases/v1.1.0-acceptance.md) remain OPEN.

2026-10-06 software regression: 2512 Python + 257 C++ = 2769 distinct
passing cases, no full-suite failures/skips. Focused source-scene suite passes
22 cases, including eight actual DDS transport cases. Fifteen CTest wrappers
are not additional tests. The verified MoveIt 2.12.4 OMPL header-layout CMake
compatibility warning is retained. Positive physical integration is pending
at this clean-source freeze; complete runtime source-fault acceptance is OPEN.

The completed positive integration
passes one actual 8 N recovery with independent physical/home/clean-exit checks.
Placement error is retained at 19.749 mm under the unchanged 50 mm limit.
This does not complete actual runtime source-service fault injection or formal
acceptance. Keep component cases and physical sample counts separate.
