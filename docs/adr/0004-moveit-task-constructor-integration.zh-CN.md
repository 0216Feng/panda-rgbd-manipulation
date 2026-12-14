[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](0004-moveit-task-constructor-integration.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](0004-moveit-task-constructor-integration.zh-CN.md)

# ADR 0004：MoveIt Task Constructor 集成

状态：2026-09-23 接受；2026-09-27 已验证碰撞场景增量。

## 背景

已验证的操作流水线由 Python 显式管理 MoveIt action 请求和 Cartesian 轨迹段。M2
要求推进 C++ 主线并增加独立的 MoveIt Task Constructor 对照，但一次性替换完整执行
路径会把框架接入、任务语义、碰撞场景、控制器执行和接触抓取混在同一项改动中。

## 决策

按与源码绑定的小步增量接入 MTC。第一步是独立 C++ 规划 smoke：使用确定性的 Panda
固定起点和一个 `MoveTo` 关节空间目标，加载同一套 Panda MoveIt 配置，并明确选择
OMPL 的 `RRTConnectkConfigDefault`。

smoke 默认无界面运行，不依赖 Gazebo、`/joint_states` 或 ros2_control；可选 RViz
启动用于查看 MTC introspection 数据。runner 解析最终 JSON 判定，为全部运行时源码
生成指纹，记录软件包版本，移除本机路径，并拒绝任何声称发生执行或物理验证的结果。

## 影响

现在可以独立验证 MTC 包加载、任务构建、具名规划器解析、求解和可视化数据发布，
后续多阶段任务若失败，可以更准确地定位原因，而不会首先受到仿真时序或控制器状态
影响。

最初增量尚未把 MTC 与现有完整抓放流水线进行对照，也不验证碰撞物、Cartesian 抓取
阶段、控制器执行、接触或放置。只有将这些能力作为独立可测阶段逐步补齐后，才能把
MTC 视为替代方案或公平的完整任务对照。

## 验证

与源码绑定的基线从固定 home 状态在 `0.303844 s` 内得到 1 个解。日志确认 MoveIt
通过指定具名配置选择了 `geometric::RRTConnect`。全程未执行轨迹，也未形成物理
结果声明。

第二个源码绑定增量串联 pre-grasp、transfer 和 return-home 三个 `MoveTo` 阶段。
完整三运动阶段任务在 `0.299680 s` 内得到 1 个解，证明串行状态传递可用且全程
未执行。

第三个[源码绑定增量](../../artifacts/baselines/m2_mtc_collision_scene_smoke_20260927/README.zh-CN.md)
增加支撑面和 4 cm 立方体。通过确定性碰撞网格搜索放置障碍，使所需端点的障碍
间隙至少为 10 mm，同时阻断直接关节 transfer。transfer 关节 1 从 -0.35 改为
-0.75 rad，因此不能与旧 smoke 当作相同任务比较。OMPL 使用 0.001 的
longest-valid-segment fraction，并明确设置 10 秒 MoveTo 超时。三次障碍运行
全部通过，单目标和无场景回归也通过。

独立审计遍历全部返回的运动子轨迹，检查阶段顺序、端点和连续性，按不超过
0.01 rad 的单关节步长重采样，并检查关节限位、全机器人自碰撞和世界碰撞。
最小采样世界间隙为 2.290-12.628 mm。离散审计不是连续碰撞安全保证，也不代表
可部署到真实机械臂的安全裕度。

第四个[源码绑定增量](../../artifacts/baselines/m2_mtc_manipulation_plan_smoke_20260927/README.zh-CN.md)
导入 Python 场景管理器的基线几何，使用原生抓取/放置生成器、IK、Cartesian、
夹爪和载荷场景阶段。三次独立运行均完成十运动阶段链。审计检查各阶段场景、
加密 Cartesian 平移、双指目标、载荷转换、局部且恢复的碰撞例外、规划抬升/
放置及回 home。TCP 已修正为避开手掌碰撞网格，放置 IK 继承已附着物体帧，
具名开爪目标从 SRDF 读取。

第五个[静态 world 增量](../../artifacts/baselines/m2_mtc_gazebo_geometry_20260927/README.zh-CN.md)
导入物理 SDF 的碰撞盒体/平面和已安装机器人模型。已加载几何回读、地面 FCL 探针与
有效模型输入指纹用于排查坐标、高度和资源不匹配。5 类有界俯仰、8 个 yaw 的搜索
在三类挑战场景各保留 3/3 完整审计解，不安全的旧放置目标被正确拒绝。
这些所选分支的直线转运未受阻，不能据此声称新增绕障效果。

此导入仅支持静态盒体/平面初始快照，不是实时 Gazebo 状态或通用 SDFormat 变换。
传感器驱动候选、物理执行和精确同场景的完整流水线受控对照仍未完成。
PlanningScene 的附着只能建模带载状态，不能证明摩擦保持或接触力。

[共享场景增量](../../artifacts/baselines/m2_shared_collision_scene_20260927/README.zh-CN.md)
将同一显式 SDF profile 接入 Python launch，并增加实际碰撞模型回读和所有权探针。
几何消息必须是 robot-state diff，不得恢复过期 ACM。当前源码 MTC 回归通过，独立的
默认 Python 物理回归也通过；较早超时仍保留。只完成了几何/模型前置条件，任务策略
和执行等价性仍未证明。
