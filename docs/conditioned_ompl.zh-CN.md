[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioned_ompl.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioned_ompl.zh-CN.md)

# 条件数感知 OMPL（开发中）

[固定源码 smoke 与保留失败](../artifacts/baselines/m2_conditioned_ompl_20261001/README.zh-CN.md)
验证接入，不证明性能提升或正式验收通过。

可选 MoveIt PlannerManager 使用已安装的 OMPLInterface，保留原有碰撞与请求约束
检查。自定义 StateCostIntegralObjective 进入实际搜索，不只是规划后评分。
现有启动默认不变。这是开发中的仅规划算法贡献，不代表正式版本、真机验证或
完成正式消融实验。

## 代价与约束

取末端平移雅可比 3×N 的最小奇异值与条件数，不混合旋转和平移量纲。
代价密度为 `1 + w_s * sigma_ref/(sigma_ref + sigma_min) + w_l * (1 - 2*margin)`。
margin 为各关节距两侧限位的最小距离除以范围，再取所有关节最小值。
OMPL 按状态空间分段积分；权重限定在 [0,100]，代价有界。
缺失或非有限运动学证据会拒绝状态。秩亏雅可比使用有限诊断上限 1e12，显式
硬约束可以拒绝；默认仅使用软代价。

使用 RRTstar 做代价优化。RRTConnect 可以遵守有效性检查，但设置代价不会让它
变成优化型规划器。该指标不是力学操作能力认证、完整姿态奇异性度量，也不
保证 Cartesian 阶段。暂不支持连续关节、非串联规划组及 OMPL 约束状态空间，
这些配置失败关闭。

对成功轨迹独立复验：最多 50,000 个样本，关节插值间隔最多 0.02 rad，单个
路点跳变不得超过 1.5 rad。碰撞、限位、请求约束及已启用的条件数硬门槛都必须
满足。`/conditioned_ompl_report` 使用 ROS 类型化消息，记录条件数、跳变、代价和
拒绝数量。离散复验不是连续时间无碰撞证明；诊断积分基于关节空间，不一定等于
OMPL 状态空间的精确代价。

## 开发 Smoke 复现

构建并 source 两个包后：

```bash
python3 scripts/run_conditioned_ompl_smoke.py --mode upstream --output artifacts/runs/conditioning_upstream
python3 scripts/run_conditioned_ompl_smoke.py --mode control --output artifacts/runs/conditioning_control
python3 scripts/run_conditioned_ompl_smoke.py --mode objective --output artifacts/runs/conditioning_objective
python3 scripts/run_conditioned_ompl_smoke.py --mode reject --output artifacts/runs/conditioning_reject
```

每轮独立进程、明确 OMPL 种子（默认 42）、独立 ROS 域，使用同一个关节任务和
RRTstar 配置。输出保留命令、源码哈希及未提交状态、依赖版本、完整日志、任务
结果和类型化诊断。反例必须得到失败任务及实际拒绝状态，不能把超时或缺失结果
当作正确拒绝。这些小样本不是统计性能比较。正式消融须提前冻结源码、全部
模型与配置、任务、种子、预算和样本数，并保留失败。
`conditioned_ompl:=true` 显式启用插件；`conditioning_objective:=false` 使用相同
审计包装和原有代价。显式种子目前仅支持关节空间 MTC smoke。

## 统一测量

关节任务在规划器外测量全部成功阶段的轨迹，包括**未修改的原版插件**。
统一采用 `panda_link8` 平移雅可比、0.01 关节插值步长、每阶段最多 50,000
个采样、L2 关节路径长度及梯形密度积分。碰撞、连续性和世界障碍物间距验证
仍独立且必须通过。任务未完整成功时指标为 null，不用零替代缺失证据。
原有 `joint_path_length_rad` 为 L1 长度，不能与新 L2 字段混用。

`planner_interface_wall_time_s` 是每次 MTC 规划流水线调用耗时，包含适配器、
时间参数化和插件审计，不是纯 OMPL 求解耗时。`planned_execution_duration_s`
和积分平方加速度来自带时间参数的规划轨迹，不是物理执行或控制器跟踪实测。
原版/包装器对照包含包装开销；包装器/自定义代价对照保留相同的包装验证策略。

可选 `--planning-budget-s` 设置每阶段预算，整任务上限为阶段数乘预算加五秒。
`--planner-range 0.4` 在各模式下对原 OMPL 规划器设置相同的扩展步长；零保留
原配置。这些参数不改变默认值，也不代表性能提升。配对实验须匹配参数、种子、
模型哈希、关节目标、场景和验收标准。例如：

```bash
python3 scripts/run_conditioned_ompl_smoke.py --mode upstream \
  --task-profile multistage --scene-profile barrier --planning-budget-s 5 \
  --planner-range 0.4 --timeout-s 45 --output artifacts/runs/upstream_barrier
```

任务明确报告规划失败并主动以退出码 1 结束，不再归类为原生崩溃，但仍不能
通过正向 smoke。其他进程异常退出、信号、traceback 和原生异常继续记为故障。

## 目标与停止诊断

类型化报告区分“有解”与“有精确解”。近似路径仍为失败；`solution_difference`
是 OMPL 状态空间到采样目标的距离，不是米或物理放置误差。没有解时为 -1。
缺失、非有限差值或近似标记都不能通过正向报告。语义依据本机
[OMPL 1.7 ProblemDefinition API](https://github.com/ompl/ompl/blob/1.7.0/src/ompl/base/ProblemDefinition.h)。

`--planner-log-level debug` 可选启用原生日志，会影响计时，不是正式测量默认值。
`--planner-goal-bias` 支持 [0,1]，-1 保留原设置。失败探索保留，不用调参成功
覆盖原失败。

原版 PRM 默认使用无限代价阈值，找到可行路径即停止；显式自定义目标通常为零
阈值。仅允许相同秒数不能隔离代价函数影响。配对代价实验中，
`--planner-objective path_length` 在各模式自定义替换之前，显式提供原路径长度
优化目标，两种最终目标均为零阈值，在预算内继续求解。默认值保留原生行为。
这是公开记录的实验配置，不是修改原版规划器、修好 RRTstar 或保证提速。见
[OMPL 1.7 PRM](https://github.com/ompl/ompl/blob/1.7.0/src/ompl/geometric/planners/prm/src/PRM.cpp)
及 [MoveIt 2.12.4 目标配置](https://github.com/moveit/moveit2/blob/2.12.4/moveit_planners/ompl/ompl_interface/src/model_based_planning_context.cpp)。

本机 MoveIt 2.12.4 导出一个不存在的 OMPL 头文件目录。CMake 兼容分支只修正
该版本的已知目录，且验证实际头文件存在；不改系统文件、不隐藏其他依赖缺失。
升级依赖时需要重新审核。
