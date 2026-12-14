[English](ik_consistency.md) | [简体中文](ik_consistency.zh-CN.md)

# 有界 IK 腕部一致性

模型绑定：[实际IK范围与保守质量指标](ik_model_binding.zh-CN.md)。

`consistent_wrist_endpoint_survey_v3` 是独立、默认关闭的只读诊断。V1 原始种子与
V2 无约束热启动观察不变，正常抓放仍使用原端点种子；本项不是物理修复。

仅引导种子1/2请求 `ik_joint7_consistency_rad=0.05`；种子0和旧客户端仍用零并调用
原 IK 路径。非零请求要求 IK 模式、已确认 READY_WORLD 来源及请求内
ATTACHED_DESCENT 预测；其他模式/阶段、非有限值、负数及未登记窗口均拒绝。

服务使用本机 RobotState 一致性向量重载；对应
[MoveIt2.12.4 KDL 实现](https://github.com/moveit/moveit2/blob/2.12.4/moveit_kinematics/kdl_kinematics_plugin/src/kdl_kinematics_plugin.cpp#L340-L365)
在重采样及接受时使用该限制，不臆测通用锁定选项行为。

按核验的 panda_arm 顺序，前六项覆盖原完整关节范围，joint7 为0.05弧度邻域；
整个窗口须满足原0.01归一化关节裕度。完整位姿、边界/FCL回调、三个种子、最多12
请求、0.2秒求解、六秒服务/4096工作保护及原40秒账本均保留，不新增IK或场景写入。

记录并独立重算实际向量、模型边界、来源种子、应用状态、解可用性、返回joint7、
直接绝对差及验证结果；越窗解在接受前拒绝。不可用解保留null，不补造零偏差；
标量还须与真实返回RobotState及端点报告一致。

一致性过滤可能早于碰撞回调，零提案不证明目标无碰撞或全局不可达。失败保留
类型与剩余种子，畸形证据直接停止，不作为几何失败重试。

```text
--endpoint-survey-policy consistent_wrist_endpoint_survey_v3
```

必须使用新 `python_consistent_wrist_endpoint_source_v3` 声明及新的原生构建/测试/
运行时证明。重建C++服务接口及Python包，不用不同构建类型重建固定传感器。四条
动作路径仍阻断，普通任务按观察设计保持FAILED，不授予资格。实际端点改善后才
接入名义/实测载物分支及新完整物理任务，v1.1正式验收仍未完成。
