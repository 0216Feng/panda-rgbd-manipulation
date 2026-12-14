# 带载转移方向约束

[English](loaded_transfer_orientation.md) | [中文](loaded_transfer_orientation.zh-CN.md)

实验性 Python 诊断选项 `--constrain-loaded-transfer-orientation` 要求现有私有带载反向分支配置和共享机械臂重定时。
launch 参数为 `constrain_loaded_transfer_orientation:=true`，默认关闭。
名义预检与实测带载转移都加入约束，不只是约束终点；其他运动阶段和夹爪控制不变。

使用 MoveIt 的旋转向量参数化，以 `panda_link0` 为参考系约束 `panda_hand`，
参考方向来自物体对齐的预放置位姿。X/Y 误差各不超过 0.05 rad，Z 误差允许到 pi。
这是逐轴旋转向量容差，不是半角为 0.05 rad 的锥体，更不保证物体接触稳定。
原有关节终点目标、4.5 rad 路径限值、三个种子及计算预算均不变；约束规划可能在这些限制内失败。

私有服务在创建规划管理器前默认将 Panda 组设为关节状态空间；方向约束请求还须核验节点参数及
管理器实际加载的组/具名规划器配置，并拒绝投影状态空间覆盖。
显式 false 不会被覆盖，但对应方向约束请求会被拒绝。
此设置旨在避开此前解析臂链外固定 `panda_hand` 时崩溃的位姿状态空间路径，不修改被约束连杆或容差。
`PANDA_PRIVATE_STATE_SPACE` 记录的是管理器配置，并非直接观察到的内部工厂。
关节空间拒绝采样可能更慢，原超时限制仍然有效；须完成新的运行验证后才能判定该崩溃已解决。

规划器正常接收该约束；私有服务另外使用 MoveIt 的 `KinematicConstraintSet`，
复查规划及时间参数化后的每个采样状态。最终 `RetimeArmTrajectory` 请求继续携带相同约束，
审批前再检查真实场景中的重定时路径。接口变化后须重新编译两个操作包。
原有 0.02 rad 关节插值、4096 采样上限和服务六秒预算保留，并非连续扫掠或物理安全证明。

独立读取器绑定名义/实测请求及其预放置目标，拒绝容差变化或缺失的请求覆盖，
最终重定时也必须确认完成约束检查。物体相对夹爪的偏移仍须通过原有 2 mm / 1 度实测检查。
组件测试不授予冻结验收或完整任务可靠性结论。

库语义：[MoveIt KinematicConstraintSet](https://moveit.picknik.ai/main/api/html/classkinematic__constraints_1_1KinematicConstraintSet.html)。
