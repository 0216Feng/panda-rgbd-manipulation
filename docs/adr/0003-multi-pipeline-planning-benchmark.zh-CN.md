[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](0003-multi-pipeline-planning-benchmark.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](0003-multi-pipeline-planning-benchmark.zh-CN.md)

# ADR 0003：多规划管线评测

状态：2026-09-22 接受；2026-09-23 扩展。

## 背景

MoveIt 的 planner ID 只有结合所属 planning pipeline 才有完整含义。仅比较三种 OMPL 配置，不能代表采样规划、轨迹优化和工业运动生成三类方法。项目需要显式、可审计的管线选择，同时不能改变已验证执行流程的默认值，也不能把仅规划结果描述成物理可靠性。

候选预验证在检查最终接触接近时会从 PlanningScene 移除目标物。单次 REMOVE diff 可能与 MoveIt 启动同步产生竞态，导致目标物错误地阻挡自身抓取路径。

## 决策

Gazebo MoveIt 启动文件同时加载三条具名管线，默认值仍为 `ompl`：

- `ompl` + `RRTConnectkConfigDefault`：代表采样规划；
- `pilz_industrial_motion_planner` + `PTP`：代表工业轨迹生成；
- `stomp` + `STOMP`：代表轨迹优化。

每个 `MotionPlanRequest` 同时写入 `pipeline_id` 与 `planner_id`。仅规划 runner 新增 `--planning-family-suite`，使用稳定矩阵键 `(pipeline, planner, scenario)`，恢复运行时校验同一键，并按管线/规划器组合汇总 CSV、JSON、Markdown 与 SVG。原有 `--planner-suite` 继续表示三种 OMPL 规划器对比。

扩大矩阵时，`--challenge-jitter-m` 会对目标和障碍施加相同的固定种子 XY 平移，在改变机械臂工作位姿的同时保持每类标准障碍拓扑。断点恢复同时校验管线、规划器、场景身份和目标坐标。

每轮都启动独立 Gazebo/MoveIt 场景，在启用碰撞检查的前提下验证全局与 Cartesian 候选轨迹，保留所有失败，并在机械臂和夹爪执行前终止。接触接近验证期间，目标管理器会周期性重发幂等 REMOVE diff，避免 PlanningScene 同步时重新引入目标物。

runner 进一步提供 `--full-pipeline-plan-only`。该模式继续禁用机械臂与夹爪执行，从确定性的 home 状态出发，依次验证接近恢复、抬升、预放置、碰撞检查下降、撤离与回 home 规划。各段规划终点作为下一段虚拟起点，不再拿未运动的 Gazebo 关节反馈与虚拟轨迹比较。预放置验证产生的碰撞检查下降轨迹会被直接复用，避免重新求解到不同 IK 分支。

报告分别统计严格预验证、已验证有界恢复、下游规划失败、仍需恢复和硬失败。严格候选通过后若放置规划失败，仍计为严格预验证成功，但不会计为完整流水线成功。

## 影响

项目现在可以比较真实规划家族，而不是只修改显示标签或依赖隐式默认值。三类方法仍有不同语义：Pilz PTP 执行确定性点到点插值，STOMP 优化初始轨迹，OMPL 在构型空间中采样。相同场景与约束使实验可控，但不意味着算法可以互换。

失败管线必须保留在分母中。碰撞拒绝与无法收敛都是有效实验结果，不是基础设施错误。这些仅规划实验不验证控制器执行、接触抓取或最终放置。

## 验证

聚焦软件测试 `74/74` 通过。在一组无遮挡 fresh-world 矩阵中，三种代表性配置都生成了严格可行候选。在一组 `center_tall_barrier` 矩阵中，OMPL/RRTConnect 成功，所选候选障碍间隙为 `3.7 mm`；Pilz/PTP 的直接路径产生 `-65.3 mm` 至 `-93.2 mm` 的有符号穿透，全部被拒绝；STOMP 正确加载，但四个抓取 yaw 均未能在 1001 次迭代后找到有效解。两组矩阵都没有发送机械臂或夹爪指令。

扩展后的源码绑定矩阵共 90 轮：37 次严格通过、46 次仍需有界恢复、7 次硬失败。另一组完整流水线 plan-only 基线在未发送控制器或夹爪命令的条件下，完成了候选选择、接近、抬升、预放置、下降、撤离与回 home 规划。首轮中央障碍 smoke 进一步暴露两个系统问题：负 Y 放置目标与停放的辅助障碍重合，并且规划可能早于必要碰撞物进入 MoveIt。runner 现会等待 `table` 与 `obstacle_block`，使用有界分支采样、验证精确预放置下降，并在该仅规划挑战中使用无遮挡的正 Y 目标区。随后与源码绑定的中央障碍基线在 3/3 个全新 world 中严格走完整条任务链。

下一份源码绑定扩展覆盖中央、正 Y 与负 Y 三类障碍。中央和负 Y 严格走完整条链；正 Y 在有界接近恢复中安全失败。其 12 个分支均未达到严格 Cartesian 接触门槛，最高 fraction 为 `0.59375`。恢复候选选择现会在存在安全分支时排除临近关节限位的候选，并在最终接触前精确对齐 OMPL 容差范围内的恢复端点。

以上仅构成规划证据。物理执行证据继续单独报告；MoveIt Task Constructor 对照与更多场景和恢复验证仍是 M2 待办。
