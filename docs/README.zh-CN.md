[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# 项目文档

## v1.3.0 · 预算约束运动规划

[发版说明](releases/v1.3.0.zh-CN.md) · [验收记录](releases/v1.3.0-acceptance.zh-CN.md)

[四方法验收与数据](releases/v1.3-dual/README.zh-CN.md) · [逐项交互演示](releases/v1.3-dual/explore.html?raw=1) · [版本计划](releases/v1.3.0-plan.zh-CN.md) · [优化型规划器与预算曲线](releases/v1.3-optimizers/README.zh-CN.md)

## v1.2.0 · 动态避障

Panda 在 Gazebo 中完成 30/30 次移动障碍横穿后的抓放与回零。快速、延迟和慢速各 10 次，平均落点误差 6.89 毫米，全部 2,486,795 个物理步均未检测到与横穿障碍物的接触。

[发版说明](releases/v1.2.0.zh-CN.md) · [验收规则](releases/v1.2.0-acceptance.zh-CN.md) · [横穿结果](releases/v1.2-crossings/README.zh-CN.md) · [复现](reproduction.zh-CN.md)

## v1.1.0

[历史实验索引](experiments.zh-CN.md)

2026 年 12 月 15 日发布。七项仿真门槛已关闭。固定、随机、避障共 140 次抓放通过，另有 20 项运动中停止通过。规划消融 65/90 有解，未证明自定义目标带来性能收益。

[发版说明](releases/v1.1.0.zh-CN.md) · [复现](reproduction.zh-CN.md) · [七项验收](releases/v1.1.0-status.json) · [完整结果](../artifacts/baselines/v1.1.0/README.zh-CN.md)

## 双语公开指南

- [共享抓取输入：共同数值，完整任务受控对比尚未通过](shared_grasp_candidates.zh-CN.md)
- [共享夹爪目标：仅统一名义目标和释放顺序](shared_hand_goals.zh-CN.md)

- [返回边参考积分一致性：显式启用的开发审计](conditioning_reference_audit.zh-CN.md)
- [十八次参考归档：一致性不等于整条任务验收](../artifacts/baselines/m2_conditioning_reference_v1_20261003/README.zh-CN.md)

- [有界自适应代价：原生诊断未改善障碍成功率](adaptive_conditioning_cost.zh-CN.md)

- [条件数感知 OMPL 开发契约](conditioned_ompl.zh-CN.md)
- [固定源码规划检查与保留失败](../artifacts/baselines/m2_conditioned_ompl_20261001/README.zh-CN.md)
- [原版/自定义统一轨迹测量与障碍失败](../artifacts/baselines/m2_conditioning_metrics_20261001/README.zh-CN.md)
- [精确/近似解诊断与 PRM 统一停止条件](../artifacts/baselines/m2_conditioning_stopping_20261001/README.zh-CN.md)
- [预声明 90 轮条件数感知规划消融协议](protocols/conditioning_ablation_v1.zh-CN.md)
- 多任务可行性与不完整采集证据

- [系统架构](architecture.zh-CN.md)
- [复现与软件 CI](reproduction.zh-CN.md)
- [演示与录制指南](demo_script.zh-CN.md)
- [GitHub 发布检查](github_release_readiness.zh-CN.md)
- [长期路线图](roadmap.zh-CN.md)
- [发布版本账本](releases/README.zh-CN.md)
- [ADR 0001：C++ 轨迹质量观察节点](adr/0001-cpp-trajectory-quality-observer.zh-CN.md)
- [ADR 0002：PlanningScene 间隙评分](adr/0002-planning-scene-clearance-scoring.zh-CN.md)
- [ADR 0003：多规划管线评测](adr/0003-multi-pipeline-planning-benchmark.zh-CN.md)
- [ADR 0004：MoveIt Task Constructor 集成](adr/0004-moveit-task-constructor-integration.zh-CN.md)
- [共享静态碰撞场景约定](shared_collision_scene.zh-CN.md)
- [显式虚拟关节状态约定](virtual_joint_state.zh-CN.md)
- [虚拟夹爪状态检查点与保留超时](../artifacts/baselines/m2_virtual_joint_state_20260927/README.zh-CN.md)
- [演示素材来源](assets/demo/README.zh-CN.md)
- [M2 抓取候选规划证据](../artifacts/baselines/m2_grasp_candidate_planning_20260922/README.zh-CN.md)
- [M2 规划家族集成证据](../artifacts/baselines/m2_planning_families_20260922/README.zh-CN.md)
- [M2 规划家族 90 组 Benchmark](../artifacts/baselines/m2_planning_families_90_20260922/README.zh-CN.md)
- M2 完整流水线 plan-only smoke
- [M2 障碍场景完整流水线 plan-only 基线](../artifacts/baselines/m2_obstacle_full_pipeline_plan_only_20260923/README.zh-CN.md)
- [M2 三场景障碍完整流水线基线](../artifacts/baselines/m2_obstacle_full_pipeline_three_scenario_20260923/README.zh-CN.md)
- [M2 MoveIt Task Constructor 规划 smoke](../artifacts/baselines/m2_mtc_plan_smoke_20260923/README.zh-CN.md)
- [M2 MTC 多阶段规划 smoke](../artifacts/baselines/m2_mtc_multistage_plan_smoke_20260923/README.zh-CN.md)
- [M2 MTC 碰撞场景规划烟测](../artifacts/baselines/m2_mtc_collision_scene_smoke_20260927/README.zh-CN.md)
- [M2 MTC 操作规划烟测](../artifacts/baselines/m2_mtc_manipulation_plan_smoke_20260927/README.zh-CN.md)
- [M2 MTC 静态 Gazebo 几何审计](../artifacts/baselines/m2_mtc_gazebo_geometry_20260927/README.zh-CN.md)

上述公开文档均维护英文和简体中文版本，可使用页面顶部的语言徽章切换。

## 工程证据

- [发布架构与可信边界](release_architecture.md)
- [载荷转运诊断](payload_transfer_diagnostics.md)
- [动态重规划结果](dynamic_replanning_results.md)
- [固定目标验收](fixed10_acceptance.md)
- [随机目标验收](random20_acceptance.md)
- [障碍场景验收](obstacle_acceptance_20260905.md)
- [验证记录](validation_20260905.md)

带日期的实验记录、机器生成报告、CSV 和 JSON sidecar 是不可变的原始证据，允许保留生成时的语言。机器可读指标为事实来源，双语公开指南负责汇总与解释，避免翻译过程改变实验数据。
