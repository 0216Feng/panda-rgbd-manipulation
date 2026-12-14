[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](attachment_readback.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](attachment_readback.zh-CN.md)

# Execution Attachment Readback

Predeclared development protocol, 2026-10-03. The rc.15 repair physical smoke
passed, but did not independently read its successful-stage live attachments.
This separate observer closes that evidence gap, not the formal v1.1.0 gates.

`observe_attachment_readback:=true` starts an independent node. Default is off.
It subscribes only to active execution candidates, task-stage events and terminal
results, and reads `/get_planning_scene`. It sends no execution action, scene diff
or collision permission. The physical pipeline does not wait on or consume it.

- Poll at most twice per wall-clock second, with at most 256 scene requests.
  Each response has a 2 s wall-clock deadline, independent of paused sim time.
- Freeze the candidate ID, JSON hash, generation, local transform, stage and mode
  at each request. Wait 0.5 s after a candidate/stage update before sampling.
  Superseded in-flight reads remain `UNOBSERVED`, not successes; late/duplicate
  callbacks cannot count. Missing services, timeouts and malformed scenes fail.
- Read the actual attached box and ACM. Compose `CollisionObject.pose` with its
  primitive pose, including their rotations. Require one target box, 50/50/80 mm
  dimensions, the expected hand frame/touch links and no duplicate world target.
  Compare to execution-owned geometry within 1 micrometer translation and
  0.00001 rad rotation; equivalent quaternion signs are accepted. These are
  geometry synchronization checks, not physical grasp tolerances.
- Require independently matched **lift and placement-descent** samples and a
  successful pipeline. A physical success with missing/failed readback remains
  a failed combined smoke; preserve physical and audit outcomes separately.

The task must be committed and rebuilt before one fresh-world Python RGB-D
check, with the existing shared candidate/35-24-35 mm policy and unchanged
collision, Cartesian, tactile and physical gates:

```bash
python3 scripts/run_shared_hand_python_smoke.py --diagnose-execution-descent \
  --observe-attachment-readback \
  --output-dir artifacts/runs/shared_hand_python_attachment_readback_20261003
```

Preserve any failure and every sample. This is one development check, not a
paired framework comparison or a reliability cohort. Cross-topic/service reads
are not transactionally locked; sampling cannot prove continuous-path collision
freedom. Independent Python measured-home and strict shutdown remain separate
work. Existing archives and rc.15 evidence are immutable.

The separate `0cacc33` check passed: 63/63 scene reads matched, covering attached,
lift, transfer and descent; independent physical lift was 0.120010 m and placement
error 0.000456 m. All three observed candidate generations and 181 Git file
bindings are retained in the source-bound archive.
No continuous-path, home-measurement, shutdown or formal reliability claim follows
from this single smoke.
