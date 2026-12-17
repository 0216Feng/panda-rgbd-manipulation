[English](github_release_readiness.md) · [简体中文](github_release_readiness.zh-CN.md)

# GitHub release acceptance

## v1.3.0 · Planning acceptance complete

[Release notes](releases/v1.3.0.md) · [Acceptance record](releases/v1.3.0-acceptance.md)

December 16, 2026. Tested commit `3e5db052` completed 160 trials across 40 independent inputs. All 8 four-method checks passed. Median barrier reduction was 40.81%, staged planning solved 40/40, and the longest solver call took 2.907 seconds rounded up. The default build keeps its existing behavior. [v1.3.0](https://github.com/0216Feng/panda-rgbd-manipulation/releases/tag/v1.3.0) was released on 17 December 2026.

The four packages covered 8,710 Python cases, 505 C++ cases and 2 sensor checks. Colcon additionally counts 38 CTest suite summaries for 9,255 records. All 341 cases initially skipped for missing private inputs passed on a name-matched replay against local originals. In both builds 6 nodes exited cleanly and workcell verification sent no execution commands.

[Study and intervals](releases/v1.3-dual/README.md) · [Acceptance record and digests](releases/v1.3.0-status.json) · [Reproduction](reproduction.md)

The [optimizer supplement](releases/v1.3-optimizers/README.md) added 360 trials. At the 3-second solver setting, median barrier reduction against BIT* was 4.78%, short of 5%. Only 5 pairs matched Informed RRT*. Neither comparison supports the claimed magnitude of improvement. A separate check used 40 new inputs and 120 trials, reserving 1 second for post-processing. Staged planning solved 39/40 and all 119 calls returned within 3 seconds. The existing 8 checks and the new interface deadline passed.

## v1.1.0

Released 15 December 2026. All seven simulation gates closed. Both workflows passed 140 pick-and-place tasks and 20 independent moving-stop checks in total. The planning ablation returned 65/90 successful plans and did not demonstrate an advantage for the custom cost.

[Release notes](releases/v1.1.0.md) · [Reproduction](reproduction.md) · [Acceptance](releases/v1.1.0-status.json) · [Results](../artifacts/baselines/v1.1.0/README.md)

Qualification passed 16/16. The frozen criteria required at least 9/10 fixed, 27/30 random with 9/10 in every stratum, 9/10 in each obstacle layout and all 10 stops per backend. Both backends passed every task. The 80 captures and 160 tasks covered 240 process scopes. Raw receipts remain local. Public data supports arithmetic and integrity checks only.

The independent Ubuntu 24.04.5 userland shares its Windows host and WSL kernel. It rebuilt four packages and passed 8,682 checks, the installed six-node graph and an empty-world SDK exit. Public CI checks software separately.
