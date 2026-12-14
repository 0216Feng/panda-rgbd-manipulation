[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_payload_contacts.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](shared_payload_contacts.zh-CN.md)

# 共享目标接触策略

这是 v1.1.0 的开发前置条件，不是正式版验收或 Python/MTC 受控对照。
可选的 `shared_payload_contacts_v1` 在正常抓取放置全过程保留已知的
50 x 50 x 80 mm 目标碰撞盒；不选择该策略时，旧模式保持不变。

| 阶段 | 目标所有者 | 允许手指接触目标 | 允许桌面接触目标 |
| --- | --- | --- | --- |
| READY_WORLD | 世界 | 否 | 否 |
| APPROACH_WORLD | 世界 | 是 | 否 |
| ATTACHED_LIFT | panda_hand | 是 | 是 |
| ATTACHED_TRANSFER | panda_hand | 是 | 否 |
| ATTACHED_DESCENT | panda_hand | 是 | 是 |
| RELEASED_CLEARANCE | 世界 | 是 | 是 |
| FINISHED_WORLD | 世界 | 否 | 否 |

只管理目标与 `panda_leftfinger`、`panda_rightfinger`、`table` 三组接触对。
目标默认允许碰撞、掌部或障碍物权限、重复所有权、外来附着物、错误几何以及
非空隐式 touch-link 集合均失败关闭。其他 ACM 权限和默认值保持不变。
世界对象与附着对象在一次场景 diff 中切换，不通过两次未经确认的发布切换。

Python 在此模式下禁用旧目标发布节点，依次读取当前场景、只合并受管接触对、
应用 diff、要求正向 ACK、回读几何/所有者/ACM，匹配后才继续。
每项服务有 2 秒墙钟期限，三项调用总评分上限为 6.15 秒，阶段事件最多 64 次。
保留原始预期与观测快照；下一次更新前还必须核对上一阶段未被外部改写。

MTC 将手指接触开放移至接近/IK 之前，将手指和桌面接触清除移至撤离之后。
逐段检查规划起终点阶段，沿用[两秒场景回读防护](execution_scene_readback.zh-CN.md)，
在更新后及全部十次控制指令发送前核验。回放检查原始快照和阶段顺序，不只信任
日志中的 `match` 标记。

可选的生成器包装层也会在 IK 之前对生成的抓取/放置场景应用相同接触权限。
MTC 生成器复制的是被监视阶段的场景；只移动相邻修改阶段并不会更新该副本。
这一适配保留目标几何、所有权和其他接触权限，见上游
[生成器实现](https://github.com/moveit/moveit_task_constructor/blob/ros2/core/src/stages/generate_pose.cpp)。

## 开发采集

先编译安装并提交源码，输出目录选用新的忽略目录。

```bash
python3 scripts/run_mtc_gazebo_smoke.py \
  --output-dir artifacts/runs/native_shared_contacts \
  --native-services --require-clean-shutdown --observe-home-feedback \
  --grasp-candidate-policy shared_palm_v1 \
  --gripper-command-policy shared_hand_goals_v1 \
  --gripper-execution-policy shared_hand_execution_v1 \
  --verify-execution-scene --payload-contact-policy shared_payload_contacts_v1

python3 scripts/run_shared_hand_python_smoke.py \
  --output-dir artifacts/runs/python_shared_contacts \
  --require-clean-shutdown --observe-home-feedback \
  --gripper-execution-policy shared_hand_execution_v1 \
  --payload-contact-policy shared_payload_contacts_v1
```

原有物理抬升、放置误差、直立姿态、独立归位反馈和干净退出门槛仍然强制执行。
不降低碰撞或笛卡尔完成率门槛。独立 smoke 不合并为成功率，也不据此给框架排名。

## 未完成边界

### 实测失败抬升恢复前置条件

2026-10-05 开发事项：Python 共享模式回调现保留最多 32 个完整世界位姿、严格递增
的接收序号/时刻及原始双指接触名字。Gazebo Pose 桥接没有消息头；接收新鲜度不
证明传感器采集时刻或真机时间同步。旧模式回调保持不变。

独立回滚事务不改变名义阶段顺序。它要求 0.035 m 恢复张开的严格动作终态、完整
且停稳的九关节新鲜反馈、双指新鲜无接触证据，以及张开之后 0.2..1 s 内十个不同
实测位姿。接收年龄最多 150 ms、采样间隔最多 100 ms，落稳幅度不超过 1 mm/
1 度，距初始参考的位移不超过 100 mm、中心高度误差不超过 5 mm、相对旋转和直立
倾角不超过 5 度。完整观测限时三秒。高度核验使用初始实测参考，不是独立桌面高度
或支撑接触测量。

只有该实测入口能从 ATTACHED_LIFT 进入 APPROACH_WORLD。单条差分移除附着体，
按实测世界位姿恢复尺寸不变的已知盒，只合并受管理接触权限，要求 ACK 与回读，
并在 Apply 之前、回读之后刷新释放证据；事务期间变化就阻止继续。冻结回放绑定
恢复辅助模块，核对原始前后释放证据和实测几何。

**自动失败抬升重试仍默认关闭。** 可选的[实测恢复协议](shared_payload_recovery.zh-CN.md)
已接入严格恢复动作、观测生命周期、回滚和实测撤离/重新接近。仍须采集真实物理
故障证据；实现与软件检查不能证明物理恢复，也不关闭受控对照门槛。

绑定源码的前置条件归档
保留 2,238 个独立通过的软件用例，以及完整位姿遥测下的独立正常物理回归。
该归档没有执行或验收物理失败抬升恢复。

- 这是离散阶段准入，不是场景锁或连续路径证明。
- 源码分离的三次实验归档
  保留两次失败和修复后七阶段、27 次回读的原生物理通过结果。原始 Python 失败不变。
  后续私有预测归档
  保留另三次失败开发探针，已推进到实际接近、闭合和双指接触，但附着 ACK 失败。
  最终原子附着修复通过软件回归。独立的
  2026-10-05 Python 物理回归
  现已通过抬升、放置、归位及 22/22 进程干净退出；不代表后端协议已匹配或正式
  对照门槛已关闭。
- 物理抬升失败后，不允许带着过期附着所有权重新接近。共享模式明确失败，
  可选恢复须通过独立的实测位姿准入验证；旧模式恢复流程保持不变。
- 已知盒的附着与释放几何使用候选/放置估计，不代表实测接触几何。Python 的
  物理标定与恢复、机械臂时序、任务起点、规划预算和快照仍待统一后才能正式对照。
- 旧附着观察器要求旧模式较宽的 touch links，不能给新策略背书；原始阶段回放
  是另一项独立检查。
- 共享模式的名义载荷路径前瞻现已接入只读 `/evaluate_payload_prediction` 服务。
  它复制并脱离受监控完整场景，只修改私有目标物所有权和三个接触权限对，在副本
  中验证 IK、笛卡尔路径和 OMPL 规划。端点、抬升、转移、下降、释放后撤离和归位
  预测不再将附着 RobotState 叠加到重复的世界目标上；旧模式保持不变。这项实现
  现有一次新的源码绑定物理回归通过；早期归档的 Python 实验保持 FAILED，正式
  样本组证据仍未完成。
- 预测最多接受 16 个笛卡尔路点、1..20 mm 步长、4,096 次有效性采样和六秒
  steady-clock 协作式预算；OMPL 单次请求最多一次尝试、五秒规划。这不是进程
  硬抢占、场景锁、连续碰撞证明或物理抓取证明。返回的源/预测快照必须与阶段
  所有者的快照一致，不一致就拒绝，不修改实际执行场景。
- 预测复用 MoveIt 的 IK、CartesianInterpolator、OMPL 和 0.001 rad 正路径容差
  TOTG（Jazzy 不接受零容差），
  随后执行有界插值碰撞检查；不发送控制器命令，也不发布 PlanningScene diff。
  服务只在显式选择共享模式时启动，原始预测场景与拒绝原因记录在任务结果中。

接口依据：[ApplyPlanningScene](https://github.com/moveit/moveit_msgs/blob/ros2/srv/ApplyPlanningScene.srv)、
[AttachedCollisionObject](https://github.com/moveit/moveit_msgs/blob/ros2/msg/AttachedCollisionObject.msg) 和
[MoveIt 2.12.4 FCL 接触处理](https://github.com/moveit/moveit2/blob/2.12.4/moveit_core/collision_detection_fcl/src/collision_common.cpp)。
布尔场景快照不能表达条件式接触回调。
