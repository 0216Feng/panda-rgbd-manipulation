[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 障碍场景完整流水线 Plan-Only 基线

这份不可变规划证据在 `center_tall_barrier` 场景中验证完整的禁执行任务链。3 次
fresh-world OMPL/RRTConnect 实验均完成严格抓取候选选择、预抓取规划、笛卡尔
对齐与接近、抬升、绕障转运、碰撞检查放置下降、撤离与回 home 规划。

- 实验次数：3
- 严格预验证成功：3/3
- 严格完整流水线成功：3/3
- 下游规划失败：0/3
- 所选路径平均障碍间距：1.6 mm
- 所选路径平均关节长度：3.765 rad
- 物理执行验证：否
- 机械臂轨迹指令：未发送
- 夹爪指令：未发送
- 源码指纹：`4477231c8ee70683ea2dfe06a791d5141b9e4870153ddd9ff3aa3edd604e4e30`

runner 会先等待 `table` 与 `obstacle_block` 都进入 MoveIt PlanningScene，再开始
规划。由于负 Y 角落已被静态辅助障碍占用，仅规划挑战将物体放到无遮挡的正 Y
目标区。候选搜索对每个抓取 yaw 使用 3 次有界 OMPL/IK 采样，并验证精确的
pre-place 到 place 路径。

这仅是规划证据，不代表物理抓取可靠性。3/3 样本的 Wilson 区间仍然较宽，后续需
扩展到更多场景家族。机器可读事实位于 `results.jsonl`、`summary.json`、
`planning_trials.csv`、`experiment_config.json` 与 `source_manifest.json`；原始
ROS 日志和生成 world 副本继续作为被忽略的本地运行数据保存。
