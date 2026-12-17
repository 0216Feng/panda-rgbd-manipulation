[English](delivery-plan.md) · [简体中文](delivery-plan.zh-CN.md)

# Delivery scope and future verification

## v1.3.0 · Motion planning under a time budget

Staged planning solved all 40 tasks. Median integral cost fell 40.81% across 24 barrier pairs against stock RRTConnect. Mean cost evaluation time fell 72.56%.

[Release notes](releases/v1.3.0.md) · [Acceptance record](releases/v1.3.0-acceptance.md)

## v1.2.0

The [milestones and exit criteria](releases/v1.2.0-plan.md) cover installed checks, dynamic scene replay, recovery and planner comparisons.

## v1.1.0

Released 15 December 2026. All seven simulation gates closed. Both workflows passed 140 pick-and-place tasks and 20 independent moving-stop checks in total. The planning ablation returned 65/90 successful plans and did not demonstrate an advantage for the custom cost.

[Release notes](releases/v1.1.0.md) · [Reproduction](reproduction.md) · [Acceptance](releases/v1.1.0-status.json) · [Results](../artifacts/baselines/v1.1.0/README.md)

Qualification passed 16/16. The frozen criteria required at least 9/10 fixed, 27/30 random with 9/10 in every stratum, 9/10 in each obstacle layout and all 10 stops per backend. Both backends passed every task. The 80 captures and 160 tasks covered 240 process scopes. Raw receipts remain local. Public data supports arithmetic and integrity checks only.

## Future changes

Check historical failures or minimal counterexamples first. Use no-motion controls for startup and scene faults, then five screening pairs and five independent confirmation pairs for intermittent failures. Preserve refusals and interruptions. Retain unaffected sealed results. Only a qualified frozen candidate can enter the formal matrix. Check attainable thresholds at task boundaries.

[Roadmap](roadmap.md) · [Acceptance criteria](releases/v1.1.0-acceptance.md)
