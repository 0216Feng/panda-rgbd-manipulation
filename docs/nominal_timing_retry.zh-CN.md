[English](nominal_timing_retry.md) | [简体中文](nominal_timing_retry.zh-CN.md)

# 名义带载时间参数化的有界重试

第二轮实时准入停在名义预验证。原始日志显示规划响应已进入校验，随后原 MoveIt 时间最优适配器出现负路径速度；另一条分支独立触发了 **4.50 rad** 关节距离下界。这是两类失败。两份归档原请求各三次只读回放均通过原长度上限，未复现时间参数化错误。回放不替换任何原始实跑结果，也不证明约 0.00089 rad 的起点差异导致失败。

私有服务参数 `private_nominal_timing_retry` 默认关闭，要求已启用原有的有界稀疏规划。包装器委托 [MoveIt 原适配器](https://github.com/moveit/moveit2/blob/jazzy/moveit_ros/planning/planning_response_adapter_plugins/src/add_time_optimal_parameterization.cpp)，只对已有路径且由该适配器返回的失败加标记。普通规划、碰撞和路径校验错误不触发重试。仅名义 `APPROACH_WORLD` 到 `ATTACHED_TRANSFER` 请求允许在同一权威场景中用原规划及墙钟预算的剩余部分重试一次；失败响应不会变成初值。时间参数化前后校验、姿态约束和采样限制仍在。

受保护的 Python 采集器可显式指定 `--private-nominal-timing-retry`；普通启动保持关闭。日志读回按顺序核对额外的规划上下文、所属节点、原时间参数化拒绝和预算，不宣称逐 RPC 关联。即便重规划成功，仍需通过原下游路径长度和实测执行门槛；旧失败不会被改判。
