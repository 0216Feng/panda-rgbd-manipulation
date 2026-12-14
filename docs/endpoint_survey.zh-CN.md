[English](endpoint_survey.md) | [简体中文](endpoint_survey.zh-CN.md)

# 只读载物端点探测

独立 V2 观察：[目标条件化腕部种子](wrist_seed.zh-CN.md)。

独立 V4 观察：[包含原俯仰姿态的接触面对齐端点](contact_endpoint_survey.zh-CN.md)。

`original_face_endpoint_survey_v1` 是默认关闭的诊断。在公开接近规划之前，对原四个
竖直方块面朝向（库存索引 0/2/4/6）执行每面原有三个种子的端点检查。每面在首个
有效 IK 端点处停止，或保留全部三次类型化拒绝。不新增种子、候选姿态、放置目标、
碰撞权限或计算限额。

私有 MoveIt 服务仍检查带名义附着方块的关节边界和碰撞。所有请求以已确认的
READY_WORLD 为来源，仅在请求内预测 ATTACHED_DESCENT。共用原 40 秒账本，服务原
0.2 秒 IK 求解及六秒截止时间不变。物体仍为原 50 x 50 x 80 mm 方块，两指位置
仍为原 24 mm。RGB-D 提供位置，竖直方块朝向仍是先验，不是视觉 6D 位姿。

为便于比较，保留普通受保护控制器配置，但四个 Action 客户端在接触 MoveGroup、
ExecuteTrajectory、机械臂或夹爪控制器前阻断发送。尝试发送会被记录，并使诊断
无效。不执行抓取、标定应用、搬运、物体物理位姿写入或私有反向搜索。只读请求前
仅进行原有初始 READY 场景设置。

```text
--endpoint-survey-policy original_face_endpoint_survey_v1
```

必须使用新 `python_endpoint_survey_source_v1` 声明，不混合竖直执行或抬升后刷新策略。
完整探测刻意以 FAILED 结束普通任务，原因固定为
`placement_endpoint_survey completed; no manipulation commanded`。专用观察判读与任务
成功分开，普通物理任务读取器拒绝该策略；不授予抓放成功、可靠性、完整路径可行性
或正式版本验收。

独立回读检查未修改的完整库存和筛选、精确手/物体放置变换、原种子和两指状态、
来源归属、全部请求顺序、预算、IK 回调观察及解中保留的载荷。有效端点不等于完整
路径，零 IK 候选回调或有限样本全部碰撞拒绝也不能证明全局不可达。
