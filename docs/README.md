[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# Documentation

## v1.3.0 · Motion planning under a compute budget

[Release notes](releases/v1.3.0.md) · [Acceptance record](releases/v1.3.0-acceptance.md)

[Four-method evaluation and data](releases/v1.3-dual/README.md) · [Interactive explorer](releases/v1.3-dual/explore.html?raw=1) · [Version plan](releases/v1.3.0-plan.md) · [Optimizing planners and budget curves](releases/v1.3-optimizers/README.md)

## v1.2.0 · Moving obstacles

Panda completed 30/30 pick-and-place tasks with moving obstacles in Gazebo, including return home. Ten fast, ten delayed and ten slow crossings yielded 6.89 mm mean placement error. No contact with the crossing obstacle was detected across 2,486,795 observed physics steps.

[Release notes](releases/v1.2.0.md) · [Acceptance](releases/v1.2.0-acceptance.md) · [Results](releases/v1.2-crossings/README.md) · [Reproduction](reproduction.md)

## v1.1.0

[Earlier experiments](experiments.md)

Released 15 December 2026. All seven simulation gates closed. Both workflows passed 140 pick-and-place tasks and 20 independent moving-stop checks in total. The planning ablation returned 65/90 successful plans and did not demonstrate an advantage for the custom cost.

[Release notes](releases/v1.1.0.md) · [Reproduction](reproduction.md) · [Acceptance](releases/v1.1.0-status.json) · [Results](../artifacts/baselines/v1.1.0/README.md)

## Public Guides

- [Shared grasp input: common literals, controlled full-task comparison still open](shared_grasp_candidates.md)
- [Shared hand goals: nominal targets and release ordering only](shared_hand_goals.md)

- [Returned-edge reference agreement: opt-in development audit](conditioning_reference_audit.md)
- [Eighteen-attempt reference archive: agreement is not whole-task acceptance](../artifacts/baselines/m2_conditioning_reference_v1_20261003/README.md)

- [Bounded adaptive cost: native diagnosis, no barrier-success gain](adaptive_conditioning_cost.md)

- [Architecture](architecture.md)
- [Reproduction and software CI](reproduction.md)
- [Demo and recording guide](demo_script.md)
- [GitHub release readiness](github_release_readiness.md)
- [Long-term roadmap](roadmap.md)
- [Release ledger](releases/README.md)
- [ADR 0001: C++ trajectory-quality observer](adr/0001-cpp-trajectory-quality-observer.md)
- [ADR 0002: PlanningScene clearance scoring](adr/0002-planning-scene-clearance-scoring.md)
- [ADR 0003: Multi-pipeline planning benchmark](adr/0003-multi-pipeline-planning-benchmark.md)
- [ADR 0004: MoveIt Task Constructor integration](adr/0004-moveit-task-constructor-integration.md)
- [Shared static collision scene contract](shared_collision_scene.md)
- [Explicit virtual joint state contract](virtual_joint_state.md)
- [Virtual hand-state checkpoint and retained timeout](../artifacts/baselines/m2_virtual_joint_state_20260927/README.md)
- [Demo capture provenance](assets/demo/README.md)
- [M2 grasp candidate planning evidence](../artifacts/baselines/m2_grasp_candidate_planning_20260922/README.md)
- [M2 planning-family integration evidence](../artifacts/baselines/m2_planning_families_20260922/README.md)
- [M2 90-trial planning-family benchmark](../artifacts/baselines/m2_planning_families_90_20260922/README.md)
- M2 full-pipeline plan-only smoke
- [M2 obstacle full-pipeline plan-only baseline](../artifacts/baselines/m2_obstacle_full_pipeline_plan_only_20260923/README.md)
- [M2 three-scenario obstacle full-pipeline baseline](../artifacts/baselines/m2_obstacle_full_pipeline_three_scenario_20260923/README.md)
- [M2 MoveIt Task Constructor planning smoke](../artifacts/baselines/m2_mtc_plan_smoke_20260923/README.md)
- [M2 MTC multi-stage planning smoke](../artifacts/baselines/m2_mtc_multistage_plan_smoke_20260923/README.md)
- [M2 MTC collision-scene planning smoke](../artifacts/baselines/m2_mtc_collision_scene_smoke_20260927/README.md)
- [M2 MTC manipulation planning smoke](../artifacts/baselines/m2_mtc_manipulation_plan_smoke_20260927/README.md)
- [M2 MTC static Gazebo geometry audit](../artifacts/baselines/m2_mtc_gazebo_geometry_20260927/README.md)

These public-facing guides have maintained English and Simplified Chinese
versions. Use the language badges at the top of each page to switch versions.

## Engineering Evidence

- [Conditioned OMPL development contract](conditioned_ompl.md)
- [Fixed-source conditioning smoke and failures](../artifacts/baselines/m2_conditioned_ompl_20261001/README.md)
- [Common upstream/custom trajectory measurements and obstacle failures](../artifacts/baselines/m2_conditioning_metrics_20261001/README.md)
- [Exact/approximate goal diagnostics and matched PRM stopping](../artifacts/baselines/m2_conditioning_stopping_20261001/README.md)
- [Predeclared 90-trial conditioning ablation protocol](protocols/conditioning_ablation_v1.md)
- Diverse fixture feasibility and incomplete capture evidence

- [Release architecture and trust boundaries](release_architecture.md)
- [Payload transfer diagnostics](payload_transfer_diagnostics.md)
- [Dynamic replanning results](dynamic_replanning_results.md)
- [Fixed-target acceptance](fixed10_acceptance.md)
- [Randomized-target acceptance](random20_acceptance.md)
- [Obstacle acceptance](obstacle_acceptance_20260905.md)
- [Validation log](validation_20260826.md)

Timestamped experiments, machine-generated reports, CSV files, and JSON
sidecars are immutable source evidence. They may remain in their original
language; their machine-readable metrics are canonical and are summarized by
the bilingual public guides.
