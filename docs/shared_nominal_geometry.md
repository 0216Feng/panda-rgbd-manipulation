[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_nominal_geometry.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](shared_nominal_geometry.zh-CN.md)

# Shared Nominal Task Geometry

An opt-in runtime prerequisite for the controlled Python/MTC comparison,
not a completed comparison. Default `task_geometry_policy:=legacy` preserves
existing candidate output and native motion bounds. Opt in with
`shared_nominal_geometry_v1` alongside the existing guarded shared palm,
hand and payload-contact policies and physical 30 mm probe.

| Nominal phase | Shared geometry |
| --- | --- |
| Object-frame palm candidates | Existing 24 candidates, 115 mm palm offset |
| Pre-grasp/approach | 80 mm along hand approach axis |
| Physical probe | 30 mm upward in robot base |
| Final lift target | 120 mm above grasp; 90 mm after native probe |
| Pre-place/descent | 120 mm above the commanded object placement |
| Released-hand retreat | 120 mm upward in robot base, fixed orientation |
| Cartesian discretization/acceptance | 5 mm / fraction 1.0 |

Python generates absolute lift/retreat poses using this exact contract, rejects
candidate/pipeline policy mismatch and checks configured probe/pre-place/retreat/
Cartesian parameters. Native MTC uses fixed matching relative distances, keeps
dense collision/orientation/continuity checks and records both planned and
retimed executed Cartesian travel. Legacy bounds and historical verdicts do
not change. The profile supports the existing tilted candidate family; release
retreat no longer follows a tilted hand axis in this mode.

## Predeclared Integration

After full Python/C++ regression and a clean source commit, run exactly one
new-world Python and one new-world native complete RGB-D manipulation capture,
serially, with this geometry profile, the existing shared execution/contact
policies and enabled measured-lift recovery but no injected disturbance.
Retain all failures, raw source/build/model/candidate/control/physical/home/
shutdown records and bilingual report. Use new output directories and preserve
the existing runner bounds (Python 300 s, native 240 s); do not restart an
observation timeout or pool previous development samples.

These are two independent integration controls, **not a matched cohort**.
Perception samples, start snapshots, exact active scenes, arm time parameterization,
planning/search budgets, post-grasp calibration and orchestration remain to be
aligned or explicitly disclosed. Python uses measured Gazebo hand/object
calibration; native uses nominal attachment geometry. Existing arm scaling and
TOTG settings differ. Python sequential screening/fallback paths and native
whole-task planning remain different. Compare no framework rankings or claimed
improvements from these controls. Recovery retreat geometry is outside this
nominal contract and remains different.

Next freeze common perception provenance/calibration, starts/scenes, phase
outcomes, arm timing and bounded search/recovery budgets; verify those against
actual runtime records before the formal comparison and repeated cohorts. All
[v1.1.0 stable gates](releases/v1.1.0-acceptance.md) remain OPEN. Each stable
release must hand off its bilingual next-version acceptance plan.

Software freeze, 2026-10-06: 2596 Python + 267 C++ = 2863 distinct cases
pass, with no full-suite failures/skips; focused shared-candidate/geometry
Python suite passes 91 cases. Fifteen CTest wrappers are not additional cases.
These software results do not prove the two complete integration captures ran.

The completed independent controls
both pass complete physical/home/clean-exit checks at a new source. Exact shared
nominal geometry is verified; matching_status explicitly leaves perception,
starts/scenes, calibrated attachment, timing/budgets and formal comparison open.
