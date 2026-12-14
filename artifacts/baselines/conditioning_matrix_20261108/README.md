[English](README.md) | 简体中文

# Resumed OMPL Conditioning Study

Source: `d463e9538f731520d58574b49c27ed6d0516e3e0`. The frozen matrix was
5 tasks x 2 planners x 3 modes x 3 seeds. Slot 1 was recorded before the
pause. The remaining 89 were executed in the same study; the original
start receipt, terminal receipt, result and worker log hashes still match.
Independent verification replayed the complete matrix and checked 3,098
source bindings. There were no evidence faults, native faults or worker
timeouts. The CSV includes all 27 unsuccessful plans.

| Mode | Audited plans | Obstacle plans meeting 5 mm sampled clearance |
| --- | ---: | ---: |
| Upstream | 22/30 | 5/18 |
| Wrapper control | 22/30 | 2/18 |
| Custom cost | 19/30 | 2/18 |
| Total | 63/90 | 9/54 |

The custom mode lost 10 percentage points of planning success relative to
either reference. On successful matched pairs, median diagnostic-cost
reductions were -0.00662% vs. upstream (19 pairs) and -0.00276% vs. control
(17 pairs), below the predeclared 5% target. RRTstar completed no transfers
in the baseline or mirrored obstacle cases. These are fixed joint-space,
plan-only experiments, not physical trials or the separate fixed-candidate
ablation. They do not establish a general planner ranking or a release pass.

Planning success by scenario, planner and mode

Per-trial CSV · [Full summary](summary.json) ·
Independent audit · Plot provenance ·
Paired cost · Sampled clearance ·
Pipeline timing

Raw captures and receipts remain local. The public CSV uses LF and trims
trailing whitespace from failure reasons only; the plot manifest names
the byte hashes of the original inputs, not the normalized CSV.
