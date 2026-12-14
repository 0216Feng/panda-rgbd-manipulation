[English](isolated_software_check.md) | [简体中文](isolated_software_check.zh-CN.md)

# Same-Host Fresh-Checkout Software Check

This diagnostic builds an independent checkout, with a new build/install/log,
home, caches and colcon defaults. It is **not a new OS or container**, does not
install dependencies or start a privileged daemon, and never performs a robot
physical trial. System packages and the host kernel remain shared.

The v1 actual check built all three packages and verified fresh prefixes, then
pytest collection failed while truncating an unlinked capture file on `/mnt/c`.
Three minimal mounted-path descriptor probes reproduced errno 2; three Linux
`/tmp` probes passed. V2 allocates a new native `/tmp` directory and verifies
that operation before cloning/building. The failed v1 remains FAILED. This
avoids the observed operation; it does not claim to repair every mount issue.

The first v2 check then ran all 4588 Python cases: 4586 passed and two archived-
structure fixture cases failed because path substitution left historical world
digests unchanged. The synthetic fixture now regenerates its world/bindings for
two distinct absolute sensor paths. Production world checks and archived captures
are unchanged. That v2 failure is retained; a repair requires a fresh checkout/check.

## Run

From a committed clean Ubuntu/WSL repository:

```bash
python3 scripts/run_isolated_software_check.py \
  --output-dir artifacts/runs/isolated_software_example --jobs 2 --execute
```

Without `--execute`, only a bound plan and empty configuration directories are
created. Every actual attempt requires a new output path; partial/failed checks
are retained, not resumed or overwritten.

The native temporary directory is recorded and retained; it is not silently
deleted on failure. Its files are runtime/test fixtures, not physics evidence.

The checkout uses read-only local Git object sharing and an exact detached
commit, not existing build/install files. Building in a separate source checkout
also prevents tests that use repository-relative default paths from finding the
maintained workspace's old libraries. No network fetch or GitHub access occurs.

The launcher clears inherited overlays/search paths, uses a fresh HOME with user
site packages disabled and loads only `/opt/ros/jazzy`. Both package and compiler
parallelism are bounded. All three packages build in Release with tests enabled.
After build, it sources only the new install, rejects unexpected overlay paths,
verifies all package prefixes and the actual imported Python module, and hashes
the newly installed sensor library. It then runs the package tests, test-result
inspection and the installed synthetic ROS graph check.

Per-stage logs and supervision records retain exit/cancellation/cleanup status.
Deadlines and inherited-tag process ownership bound cancellation, including
compiler/launch descendants. A failed stage stops later checks; a worker success
cannot override forced cleanup, missing stages or supervisor cancellation. The
top-level `result.json` is authoritative; `worker_result.json` is not sufficient.

## Scope

- `same_host_fresh_workspace_verified` may become true only after every stage.
- `clean_os_verified`, `container_run` and `physical_execution_verified` remain false.
- The graph uses synthetic poses/dry-run, not Gazebo contact or camera accuracy.
- Gazebo Sim 8.11.0 EXACT is unchanged; unsupported versions fail configuration.
- A newly built sensor binary can differ from the old registered binary. Its
  hash is recorded, not replaced with a historical fingerprint or silently used
  to regrade old physics. New physical protocols need their own runtime binding.
- Source identity is checked before/after; the maintained build/install is not
  a fallback. Missing dependencies are reported, never installed or skipped.

Implementation/command fixtures do not prove an actual check passed. Inspect the
source-bound result and logs. Even an actual pass closes only the same-host
fresh-workspace question, not the [clean-environment stable gate](releases/v1.1.0-acceptance.md).
