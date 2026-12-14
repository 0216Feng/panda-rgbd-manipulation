[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioning_cache_ablation_v1.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioning_cache_ablation_v1.zh-CN.md)

# Exact-State Cache Diagnosis V1

Predeclared 2026-10-02; [machine protocol](conditioning_cache_ablation_v1.json).
[Pre-execution checks](conditioning_cache_ablation_v1-software.json): 934 pytest,
61 Google Test cases and six wrappers pass (995 distinct / 1,001 checks). Both
packages build; the second build has no repeated clock-skew warning. Historical
2,186/171 source bindings still verify. These checks do not prove native benefit.
Preserve the negative [90-trial study](../../artifacts/baselines/m2_conditioning_ablation_v1_20261001/README.md)
and [callback profile](../../artifacts/baselines/m2_conditioning_callback_profile_v1_20261001/README.md).
No revised objective, collision relaxation, retry, fallback or retroactive budget.

Twelve fresh processes: baseline free and previously difficult baseline barrier,
RRTstar objective enabled, three original seeds, cache capacities 0/8192. First
capacity is balanced across six matched blocks. Each stage 3 s, task 14 s,
capture 40 s, worker 100 s. Freeze Git source/protocol/installed interfaces first.

Cache is default-off, request-local, bounded LRU (maximum 32,768 entries), exact
64-bit floating keys, no rounding. Enabled only for bounded one-DOF joint-space
variables with matching dimension; complete initial non-group state, model, tip
and policy are fixed per request. Invalid keys fail closed; invalid computed
metrics are not stored. Expensive computation is outside the mutex, so concurrent
misses may duplicate work. No collision/path-constraint result is cached.

Every 256th hit is independently recomputed and compared across all metric fields.
Mismatch poisons the request and rejects any positive trajectory. Independent
post-solve audit bypasses the cache. Check entry bounds, effective capacity,
invocations = hits + uncached computation attempts + invalid inputs, parity count
= floor(hits/256), no parity failure, and one typed report per pipeline call.
All attempts remain, including solver failure and missing evidence/native faults.
Bind source/install/model globally and scene/start/goals/stages within pairs.

Metric invocation time now includes cache lookup; it is not pure SVD duration.
Parity recomputations are separate from uncached miss attempts. Nested/threaded
timings must not be added or interpreted as CPU utilization. Report common
trajectory metrics only for audited positive tasks; failures are not zero cost.
Report a separate 5 mm barrier quality gate; free-space clearance is not applicable.

Descriptive diagnosis target: all 12 cells valid, 18 matched pipeline-call duration
means, median per-invocation duration reduction >=25%, no all-attempt plan success
loss. Compare matched calls including failed tasks; differing sampled states limit
interpretation. This is not a statistical, trajectory-quality, general-planner or
physical claim, and does not replace the original 5% cost/10-point loss gates.
Missing paired calls fail the target; no positive claim from a development subset.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_conditioning_cache_ablation.py \
  --output artifacts/runs/conditioning_cache_ablation_v1
```

Keep all captures and source bindings. Software/parity tests are prerequisites,
not proof of native performance. M2 full-task/framework/physics/clean reproduction
and stable acceptance stay open. Historical archived source inventories remain
scoped to their frozen snapshots, not today's added cache header.
