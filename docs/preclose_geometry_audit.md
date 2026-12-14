[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](preclose_geometry_audit.md) [![Simplified Chinese](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](preclose_geometry_audit.zh-CN.md)

# Preclose Relative Geometry Audit

Development diagnosis, not stable acceptance or a physical reliability cohort.
The frozen capture
finds 12/24 nominal-open finger interferences masked by approach permissions,
versus 0/24 at the initial opening. No physical improvement is claimed.
The frozen 8 N run at source `6ea236b` stopped before closing: the target moved
6.2 mm, exceeding the unchanged 2 mm preclose stability gate. Both finger contact
flags were present before closing. This does not prove one unique physical cause.

The declared read-only matrix is 24 `shared_palm_v1` transforms x two symmetric
finger positions (35 mm commanded open; 40 mm initial open) x two private contact
phases (`READY_WORLD`, `APPROACH_WORLD`): 96 rows. It uses the same project
Gazebo URDF, Panda collision mesh files and semantic model as the Python launch.
It binds expanded URDF/SRDF, mesh hashes, clean Git source, Release compiler
arguments, object and installed executable. No controllers, Gazebo, IK or planning
servers are started. Full-robot MoveIt collision checks retain bounded contact
pairs and penetration depths; the source scene must remain unchanged.

The arm stays at canonical home. For each candidate, the box is transformed so
the relative hand/object geometry matches that candidate exactly. This isolates
hand/object interference; the box need not be upright in the world fixture.
It does not establish grasp reachability, table/obstacle clearance, continuous
approach validity, contact force, dynamic stability or physical task success.
Allowed finger contacts are compared with the unmasked result, not graded as
physical success. Truncated contacts, matrix gaps and changed source/build fail
the evidence check. No expected collision outcome or policy change is assumed.

After a Release build and clean source commit:

```bash
python3 scripts/run_preclose_geometry_audit.py --output artifacts/runs/preclose_geometry_v1
python3 scripts/run_preclose_geometry_audit.py --output artifacts/runs/preclose_geometry_v1 --verify
```

Archive results before changing admission or candidate selection. Any subsequent
physical capture must use its own clean source boundary and retain the earlier
failure. Candidate inventory, hand commands and all safety gates remain unchanged
by this diagnostic.
