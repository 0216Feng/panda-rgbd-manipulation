[English](README.md) | 简体中文

# Actual Same-Host Fresh-Checkout Software Check

Three source-bound attempts retain two failures before the successful
`d73e3f32eb169b130af26f16fd134e9594b9ace8` check. This is **not a new OS,
Docker run or physics validation**. Only local Git objects and installed system
dependencies are shared; source checkout, build/install/log, HOME, defaults and
test temporary storage are new. Maintained-workspace binary fingerprints match
their pre-check registered values.

| Attempt | Source | Build/prefix | Python | Outcome |
| --- | --- | --- | --- | --- |
| Mounted temporary storage | `f173390` | Three packages pass | collection aborts | FAILED, retained |
| Native temporary storage | `38576c7` | Three packages pass | 4586/4588, two fixture failures | FAILED, retained |
| Rebased synthetic fixture | `d73e3f3` | Three packages pass | 4608/4608 | SUCCESS |

All attempts also pass 374 Google Test cases in 24 CTest wrappers and one sensor
Stop concurrency harness. In the final run, colcon reports **5007 checks**:
4608 Python + 374 gtest cases + 24 wrappers + one sensor harness. Do not call
5007 distinct Python/gtest cases; that distinct count is 4982. The sensor harness
retains three expected original overlap timeouts and five successful serialized
scenarios; it is not a complete SDK-world shutdown proof.

Final installed graph: six nodes cleanly exit, synthetic pose/candidates/task
history and C++ metrics agree. Its `physical_execution_verified` is false.
New sensor SHA256 `5fe50e93811ac5bfdda430f96eb7c71100c7edb71d4251625f57c5056b59ffcf`
differs from the old registered library; that difference is recorded, not hidden
or used to regrade old physics. Gazebo Sim 8.11.0 EXACT is unchanged.

## Repairs And Verification

Three mounted-path descriptor probes reproduce errno 2 on truncation after
unlink; Linux `/tmp` passes three probes. V2 uses a fresh native temporary path.
The next run exposes a synthetic archive fixture that replaced paths but kept
old world digests. Only that test fixture now rebuilds synthetic world/bindings
for two absolute paths; production validators and physical archives are untouched.

```bash
python3 artifacts/baselines/isolated_software_20261028/verify.py
python3 artifacts/baselines/isolated_software_20261028/verify.py --with-git
```

These checks verify the public derived summary/hashes and optional historical
source blobs, not recompilation or private logs. Raw environment paths, JUnit,
commands, compile records and failed logs remain in local evidence. Re-run the
[documented fresh-checkout tool](../../../docs/isolated_software_check.md) for an
actual software check. A clean Ubuntu/container and fresh physical acceptance
remain separate OPEN gates; no stable release or remote upload is awarded here.
