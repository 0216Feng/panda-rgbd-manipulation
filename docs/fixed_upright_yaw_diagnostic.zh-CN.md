[English](fixed_upright_yaw_diagnostic.md) | [简体中文](fixed_upright_yaw_diagnostic.zh-CN.md)

# 固定直立抓取朝向诊断

为排查仿真抬升中的物体偏转，Python 任务入口可通过
`--grasp-selection-policy` 指定原有的直立 0° 或 270° 候选：
`diagnostic_fixed_upright_yaw0_v1` 或 `diagnostic_fixed_upright_yaw270_v1`。
两种诊断默认关闭，仅支持带输入保护的共享候选、直立种子优先、最终时间参数化和净空检查。

候选清单、规划顺序、IK 种子、候选位姿和正常可行性检查不变。诊断只从正常通过的候选中选择指定候选；指定候选不可用时，不改用其他候选，也不使用关节裕度回退。每次实际闭合夹爪前都复核候选标识和实际朝向。附着位姿、接触及碰撞门槛不放宽。

对照使用同一份 RGB-D 快照和两个全新世界。即使指定候选未到抬升阶段，也保留原始结果。两次运行仍可能产生不同的规划路径和关节分支，不能据此证明朝向因果关系、可靠性或正式发版验收。
