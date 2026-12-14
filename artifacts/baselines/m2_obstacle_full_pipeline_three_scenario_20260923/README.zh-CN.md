[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 三场景障碍完整流水线基线

这份不可变规划证据将完整流水线 plan-only 验证扩展到三类障碍场景。每轮都启动
全新的 Gazebo/MoveIt world，等待必要 PlanningScene 物体就绪，并保持机械臂与
夹爪执行禁用。

- 实验次数：3
- 严格预验证成功：2/3
- 严格完整流水线成功：2/3
- 恢复阶段下游失败：1/3
- 硬失败：0/3
- 物理执行验证：否
- 源码指纹：`35ae78288768d814039142ce2a5e33df5e135dc639237da210c01a34e0b80358`

| 场景 | 结果 | 含义 |
| --- | --- | --- |
| `center_tall_barrier` | 严格完整链通过 | 抓取、转运、放置、撤离与回 home 均完成规划 |
| `negative_y_barrier` | 严格完整链通过 | 镜像障碍布局仍可达 |
| `positive_y_barrier` | 恢复阶段下游失败 | 无严格接近路径，有界 OMPL 恢复无法到达接触分支 |

保留的正 Y 失败不是基础设施故障。12 个抓取分支在碰撞检查 Cartesian 接触路径上
最高仅达到 `0.59375`。选中的有界恢复分支保持 `0.406` 的健康归一化关节余量，
但仍在 `ompl_to_approach_recovery` 安全失败，暴露当前单侧抓取几何的方向性可达
限制。

机器可读事实位于 `results.jsonl`、`summary.json`、`planning_trials.csv`、
`experiment_config.json` 与 `source_manifest.json`；原始 ROS 日志和生成 world 副本
继续作为被忽略的本地运行数据保存。
