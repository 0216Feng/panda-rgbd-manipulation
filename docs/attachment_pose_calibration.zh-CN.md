[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](attachment_pose_calibration.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](attachment_pose_calibration.zh-CN.md)

# 载荷姿态标定

开发证据：源码 b105d2f
的独立 pilot 和预声明三场景 Python 组通过独立回读及正常退出。实测标定旋转为
0.559-1.387 度，原失败记录的 23.234 度目前仅完成离线验证。OMPL 回退已有软件
覆盖，但未在这些成功捕获中触发。源码 fd769c5 的独立
原生开发采集
通过物理放置、回零和正常退出，校准角度 1.272 度、放置误差 1.600 毫米。
仍需新双流程资格验证、大角度物理覆盖和完整批次，不能合并这些开发组的统计。

`python_owned_attachment_pose_calibration_v2` 是 Python 开发流程的显式可选模式，
用于处理抓取过程中发生转动的物体。默认 `auto` 请求仍选择既有平移标定。

初始目标中心和直立姿态先验仍来自冻结 RGB-D 输入。在既有抬升探针成功后，
新模式使用已记录的 Gazebo 物体旋转变化和共享实测 FK 响应，更新手部到物体的
完整位姿。来源明确记录为 `simulator_pose_delta_plus_initial_orientation_prior`，
并标注 `visual_6d_pose=false`。该方法不估计未知的初始视觉姿态。

先把物体旋转变化转换到机械臂基坐标系，再作用于初始先验。放置目标使用完整
变换计算：

```text
base_T_hand_goal = base_T_object_goal * inverse(hand_T_object)
```

初始放置端点检查及标定后的放置都使用共享的直立物体目标，预放置点从计算
所得的手部目标重新生成。候选对称旋转仍保持放置物体中心不变。

真实执行时，完成度不足但有效的笛卡尔转运响应，在原笛卡尔重试后可使用既有
的一次性实测状态 OMPL 回退。触觉和载荷刚性检查仍须通过，部分笛卡尔轨迹不
执行。无效响应及虚拟执行保留失败路径，继续使用同一个共享计算预算。

准入保留 20 毫米平移范围，增加 30 度旋转范围。标定事务期间物体继续转动
超过 1 度时拒绝更新。既有新鲜/静止反馈、150 毫秒观察、读取/应用/回读确认、
归属/接触检查及 6.15 秒事务预算继续适用。该模式要求受控共享标称执行和
双连杆实测 FK 采样策略。

在既有源码绑定 Python 采集命令中增加：

```text
--owned-attachment-calibration-policy python_owned_attachment_pose_calibration_v2
```

对应 launch 参数为
`owned_attachment_calibration_policy:=python_owned_attachment_pose_calibration_v2`。
采集器记录显式请求并检查实际生效的策略。此实验选项与既有冻结回归协议的
来源身份不同，单次开发采集不授予正式批次门槛。仍需新的双流程物理资格验证。

## 原生开发模式

原生对应模式通过
`--native-payload-calibration-policy native_measured_attachment_pose_suffix_v2`
显式启用，使用相同的基坐标旋转增量、初始姿态先验及 20 毫米 / 30 度准入范围。
默认 `none` 和原生 v1 纯平移模式保持不变。MTC 使用更新后的完整附着变换规划
直立物体放置目标，校验新后半段后经既有控制器适配层执行，不使用 `Task.execute()`。

后半段规划完成后，以及模型应用确认并回读后，分别记录原始物体位姿和九关节
夹持反馈。两个检查点均要求 150 毫秒内的新鲜观察、物体漂移不超过 2 毫米 / 1 度，
关节相对标定时的变化不超过手臂 1 毫弧度、手指 0.1 毫米。独立 Python 回放重建
附着变换，按顺序核对两个检查点，并拒绝第二次检查前发出的后半段指令。
既有接触、碰撞、任务预算及物理终态仍须分别通过。这些属于实现校验，不代表
原生物理可靠性已达标；更广泛的原生物理覆盖和双流程完整批次仍待完成。

相关文档：[平移标定](python_attachment_calibration.zh-CN.md)、
[源码绑定回归](random_regression_runner.zh-CN.md)和
[正式验收](releases/v1.1.0-acceptance.zh-CN.md)。
