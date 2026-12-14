[English](README.md) | 简体中文

# Explicit-Goal Obstacle Qualification

The registered suite ran in WSL at `5818dafcd6a9f00a82c8313466866ec17b1af790`.
All three new RGB-D sources passed; the two backends shared the frozen scene inputs.
The opt-in acquisition-time diagnostic was not enabled. Observed results:

| Barrier | C++/MTC | Python |
| --- | --- | --- |
| Center | Passed physical placement and Home (1.52 mm, 152.50 s) | Failed before motion: 40 s computation budget exhausted after 24 planning requests |
| Positive Y | Not run | Picked and transferred; budget exhausted before dispatch of descent segment 3/6 |
| Negative Y | Not run | Not run |

The positive-Y failure was recorded as a controller fault and halted the suite.
The budget ledger has no controller wait for that goal. The deadline ledger marked
transport before entering the proxy that refused it; there was no new goal UUID
or controller result. The failed verdict and halt are preserved, not reclassified.
The supervisor reported no forced cleanup or remaining owned processes.

Read-only replay verified the attempt manifests and frozen input files and
recomputed all six recorded source/task verdicts, including both failures.
See cohort digests. Raw captures stay local. Qualification is not
passed; the three unrun slots are not failures or replacements. Next priority is
reducing unnecessary Python pre-grasp work within the unchanged 40 s budget, then
re-running qualification on a newly frozen candidate. The subsequent telemetry
fix passed 239 focused Python tests; no post-fix physics pass is claimed.
