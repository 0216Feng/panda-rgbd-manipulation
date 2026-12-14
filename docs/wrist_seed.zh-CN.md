[English](wrist_seed.md) | [简体中文](wrist_seed.zh-CN.md)

# 目标条件化的 Panda 腕部种子

独立V3验证：[有界IK一致性](ik_consistency.zh-CN.md)。

`goal_conditioned_wrist_endpoint_survey_v2` 是独立命名、默认关闭的只读观察模式，
V1 声明、种子和结果保持原样。**正常抓放流程目前仍不使用该种子策略**，还需要
接入名义/实测载物分支并完成整条物理任务验证。

对 12 个记录碰撞候选的离线 KDL FK 与请求手位姿的误差不超过 6.19e-7 米/
8.46e-7 弧度，单个腕部偏移关系与 KDL link5 原点的差异小于 1e-9 米。
该关系仅用于几何热启动，不替代 FK/IK 引擎或网格碰撞检查。无本机路径的数值夹具
明确属于模型 FK 数据，不是物理位姿测量。

支持的源码 Panda 链具有 joint6/link5 共点、joint7 的 0.088 米 x 偏移、固定法兰
0.107 米 z 偏移，以及登记的手部偏航/joint7 软限位。实际 WORLD_OBJECT_GEOMETRY
响应必须含未改动的静态辅助盒；其世界或 panda_link0 位姿按登记安装变换归一化。
模型字节同时绑定到捕获源码清单与实际节点元数据。

建议 joint7 使模型腕部原点偏移在请求手部平面内远离辅助盒中心，仅改变原两个
home/elbow 种子的 joint7。种子 0、其他关节、手指、载荷、精确手目标、候选库存、
碰撞权限、三个种子/12 次请求上限、0.2 秒 IK、六秒服务和 40 秒任务限制不变。
超出裕度或不支持的几何会拒绝而不截断；全部结果仍须通过原私有 KDL/MoveIt
边界和碰撞检查。

```text
--endpoint-survey-policy goal_conditioned_wrist_endpoint_survey_v2
```

必须使用新 `python_wrist_endpoint_source_v2` 声明。四条动作路径仍在 SDK 发送前
阻断，观察完成与普通 FAILED 任务分开，不授予抓放、可靠性或资格通过。建议原点在
AABB 外，不证明完整机械臂 IK、其他连杆间隙、载物路径或物理抓取可行。

只有新的实际端点结果改善后，才继续把策略同时接入名义与实测载物分支，再执行新
完整抓取/抬升/搬运/放置/退出/回零任务，原物理门槛全部保留。
