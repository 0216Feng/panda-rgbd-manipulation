[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 抓取候选规划证据

本精简证据包由提交 `ee857da` 生成。每次实验均启动全新的 Gazebo/MoveIt
PlanningScene，对抓取候选执行带碰撞检查的 OMPL 与 Cartesian 路径预验证，
但不会向机械臂或夹爪发送执行指令。

## 结果

- 矩阵：3 个静态障碍场景 x 3 个 OMPL 规划器，共 9 次实验。
- 严格预验证：6/9（66.7%，95% Wilson 置信区间 35.4%-87.9%）。
- 安全拒绝：3 个 `positive_y_barrier` 实验均需要有界恢复策略，因此记为失败。
- 物理执行验证：否。
- 固定候选消融：完整评分配置改变了 1/6 个首选候选，并将所选候选的平均
  障碍间距从 5.3 mm 提高到 7.4 mm。

![规划器对比](planning_summary.svg)

![抓取评分消融](grasp_ablation.svg)

最大关节步长与曲折度是规划连续性/平滑度代理指标，不是控制器跟踪指标。
三个被拒绝的实验保留在分母中，避免仅依靠恢复策略的候选虚增成功率。

## 证据文件

- [`planning_trials.csv`](planning_trials.csv)：每次实验的场景、规划器、结果、
  指标和失败原因。
- [`summary.json`](summary.json)：聚合指标与置信区间。
- [`grasp_ablation.csv`](grasp_ablation.csv)：固定候选集评分策略回放。
- [`source_manifest.json`](source_manifest.json)：runner、ROS 包、launch、配置与
  测试文件的 SHA-256 指纹。
- [`experiment_config.json`](experiment_config.json)：精确实验参数及对应源码清单哈希。

原始 ROS/Gazebo 日志和生成 world 保留在本地 `artifacts/runs/`。该证据只衡量
规划质量，与 [`../v1.0.0/`](../v1.0.0/README.zh-CN.md) 中的物理可靠性证据严格分开。
