[English](github_release_readiness.md) · [简体中文](github_release_readiness.zh-CN.md)

# GitHub release acceptance

## v1.1.0

Released 15 December 2026. All seven simulation gates closed. Both workflows passed 140 pick-and-place tasks and 20 independent moving-stop checks in total. The planning ablation returned 65/90 successful plans and did not demonstrate an advantage for the custom cost.

[Release notes](releases/v1.1.0.md) · [Reproduction](reproduction.md) · [Acceptance](releases/v1.1.0-status.json) · [Results](../artifacts/baselines/v1.1.0/README.md)

Qualification passed 16/16. The frozen criteria required at least 9/10 fixed, 27/30 random with 9/10 in every stratum, 9/10 in each obstacle layout and all 10 stops per backend. Both backends passed every task. The 80 captures and 160 tasks covered 240 process scopes. Raw receipts remain local. Public data supports arithmetic and integrity checks only.

The independent Ubuntu 24.04.5 userland shares its Windows host and WSL kernel. It rebuilt four packages and passed 8,682 checks, the installed six-node graph and an empty-world SDK exit. Public CI checks software separately.
