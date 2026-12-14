[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# 条件数感知 OMPL 开发检查点

运行源码：`fdabb292feb4e9cea68ed6a5ad7e65f5260750e6`。
四轮独立进程，种子 42、RRTstar、相同单个关节目标、10 s 规划预算、45 s 启动
看门狗；保留源码和已安装二进制/消息接口哈希。
**四项检查均满足预期**：三个正例规划成功，一个硬约束反例明确拒绝。
这不是四次抓取任务成功。

| 模式 | 任务结果 | 类型化报告 | 规划代价调用数 | 关节长度（rad） | 诊断积分 |
| --- | --- | --- | ---: | ---: | ---: |
| 原版插件 | SUCCESS | 原版不提供 | 不适用 | 见任务结果 | 不适用 |
| 审计包装、原有代价 | SUCCESS | SUCCESS | 0 | 0.435359 | 0.773549 |
| 自定义优化目标 | SUCCESS | SUCCESS | 422429 | 0.435374 | 0.773580 |
| 硬 margin 0.5 反例 | 按预期 FAILED | FAILED，拒绝 3 个状态 | 0 | 不适用 | 不适用 |

对照与自定义目标使用相同诊断积分，即使搜索关闭了该代价也照常测量。
这些近乎相等的短路径**不能证明性能改进**。
`search_cost_evaluations` 统计独立轨迹复验前的代价调用，也包含 OMPL 原生路径
简化。未知或失败路径的零值不能解释成有效的零代价轨迹。

四份固定提交清单的 80 个文件到 Git 绑定均已核对。
最终软件回归：754 项 pytest、40 项 gtest 及 5 项 CTest 包装通过，共 799 项
检查，零错误/失败/跳过。软件契约检查不等于物理试验。

## 保留的早期失败

- `exploratory_01`：目标采样中 SIGSEGV。MoveIt 2.12.4 采样器会转换到具体
  MoveIt 检查器并调用 verbose 重载，通用 OMPL 包装不兼容。修复后继承该类型，
  转发重载、保留碰撞与缓存语义，并在替换前停止采样。
  [上游源码](https://github.com/moveit/moveit2/blob/2.12.4/moveit_planners/ompl/ompl_interface/src/detail/constrained_goal_sampler.cpp)。
- `exploratory_02`：轨迹成功，但旧生成消息缺少新增的代价调用计数，证据失败。
- `exploratory_03`：修复后集成通过，运行时仍是未提交工作树。

这些早期清单和原始日志哈希全部保留，但不宣称是可复现的 Git 绑定对照。
公开副本替换机器根路径并清除日志行尾空格；原始哈希对应规范化之前的文件。
首次使用已过期 launch 参数文件的 GDB 失败也保留，它不能用于诊断搜索崩溃。

[技术契约](../../../docs/conditioned_ompl.zh-CN.md)包含代价密度、不支持的配置、
离散复验边界及复现命令。多场景/种子正式消融、完整操作集成、扩大物理回归和
v1.1.0 正式验收仍未完成。不宣称真机执行或正式发布，既有 rc.11 标签保持不变。

汇总 | [源码绑定](source_bindings.json)
