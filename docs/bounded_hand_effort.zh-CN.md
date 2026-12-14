[English](bounded_hand_effort.md) | [简体中文](bounded_hand_effort.zh-CN.md)

# 有界夹爪 Effort 组件

`bounded_hand_effort_3n_v2` 是命令构造组件，尚未成为正常抓取策略，也不是实测力
控制器。原共享波形不变；v2 保留终点目标/容差，但首点改为零时刻的实际控制器
参考，终点在 2 秒处，时序与旧波形不同。

独立波形从此前已确认的前馈（每个移动关节 0 或 -3 N）渐变到闭合时 -3 N、
张开时 0 N。两关节轴向相反，但负 effort 都表示闭合。释放从已保持的前馈
开始逐渐撤去，不用估算力替代反馈。

JTC 的 effort-only 接口将轨迹 effort 叠加到 PID 输出；本机 4.39.0 成功后保留
末点。这是控制器语义，不代表本项目已经实测到保持力。
[官方文档](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)、
[版本源码](https://github.com/ros-controls/ros2_controllers/blob/4.39.0/joint_trajectory_controller/src/joint_trajectory_controller.cpp#L1888-L1897)。

若直接叠加到原 +/-20 N PID 输出，会超过原总限制。因此独立配置只将 PID 输出
夹限缩为 +/-17 N，给 -3 N 前馈留余量。P/I/D、几何、摩擦及 20 N 硬件限制
不增大。双语言构造相同命令/合同，不修改原控制器 YAML。仍要求 splines、闭环
及实测控制器初始化。零时刻首点跳过内部从总输出初始化 effort 的区间；首点位置
使用新鲜的已确认控制器参考，且与实测位置相差不得超过原 4 毫米终点容差，保持
参考与 effort 连续。这不是旧的实测首点波形。未接入运行的 v1 不获运行准入。
[轨迹语义](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html)。

运行接入前，须核验准确控制器版本、active effort-only 接口、模型限力、实际
参数回读及新鲜反馈，将前一参考/effort 绑定到已确认历史，在当前接触阶段审计
参考与实测位置之间的包络，并观察成功后保持及释放
时的控制器 reference/output。输出 effort 不是接触压力传感。传输/动作失败仍
保持失败；还需新的物理抓放/回零和停止试验。组件测试不授予抓取、力闭环、
可靠性或正式发布通过。

4.39.0 状态话题不发布 `reference.effort`。独立观察器要求 control_toolbox 4.10.0、
零积分/速度前馈/死区和已回读的增益/夹限，用输出减去配置中的饱和 PID 项重建
保持命令。这明确是推导的命令证据，不是直接前馈或接触力测量；保留原 p/v/
error/output、双时钟、缺失拒绝及完整一秒保持窗口核查。
[JTC 发布实现](https://github.com/ros-controls/ros2_controllers/blob/4.39.0/joint_trajectory_controller/src/joint_trajectory_controller.cpp#L1342-L1372)、
[PID 实现](https://github.com/ros-controls/control_toolbox/blob/4.10.0/control_toolbox/src/pid.cpp#L307-L413)。

## 隔离 SDK 测试

构建工作空间后，显式开发测试入口为：

```bash
python3 scripts/run_bounded_hand_effort_probe.py \
  --sensor-implementation serialized --sensor-binding absolute_sdf \
  --output-dir artifacts/runs/CHOOSE_A_NEW_EFFORT_PROBE_DIRECTORY
```

采集器创建仅本机发现的独占 Gazebo 实例。子节点回读 active 接口/有效参数，
预留 PID 余量，不移动机械臂地验证闭合/保持/张开/释放，最后恢复原夹限。
独立判读检查实际 ROS goal、原始遥测、绑定终态的保持窗口及 SDK 库映射；原
SDK interaction v1 不变。实际同源采集通过前不授予该入口资格，不可对硬件控制器
运行子节点，不把空夹爪成功视为抓取成功；正常抓放不启用此档位。

## 完整任务包络

`hand_reference_feedback_envelope_v1` 按每指不超过 1 毫米步长生成实测位置→参考→
目标的并集，七个机械臂坐标保持不变，沿用有限值和参考/反馈不超过 4 毫米的
准入。Python/C++ 保留准确端点和两指独立轨迹。这只提供样本，不授予无碰撞或
执行通过：任务适配器还须逐点检查实际当前接触阶段场景，并在发送前拒绝反馈/
所有权变化，不静默替换旧夹爪审计。

## 任务拥有的配置事务

`task_owned_hand_effort_configuration_v1` 通过任务已有的有界 RPC 入口异步核验
active 控制器、参数/回读、原子余量预留及恢复。RPC 工作准入原任务计算预算，
不伪装成控制执行排除等待。停止/失效代际的迟到回复不能推进后续步骤，但已
确认的迟到参数写入仍记录。恢复要求新鲜、静止、零前馈证据及动作已确认终态；
否则保留余量夹限，由独占 SDK 停止清理，不能在 -3 N 保持时恢复 20 N。
该配置组件不发送运动目标。

## 显式启用的 Python 任务接入

`shared_hand_effort_execution_v2` 将该合同接入 Python 任务已有的独占夹爪动作
路径。它仅用于开发，不是默认策略，也不是已冻结 v1 验收档位的别名。要求单次
物理执行、独占机械臂动作期限、共享数值限制、累计计算预算和拥有确认记录的
物体接触阶段。原生 C++ 任务执行尚未接入；共享命令构造器不能算运行行为对齐。

每次夹爪动作前回读 active 控制器及有效参数，检查实测/参考/目标碰撞包络，
发送前再次核验参考和已确认的接触场景归属。严格动作成功及实测终点通过后，
仍需至少一秒仿真时间的原始控制器保持证据，且不得超过原五秒终点期限，之后
才能推进下一步骤。机械臂运动期间也监测已保持前馈。过期、变化、缺失或越界
数据均拒绝，不据此重试，也不将 aborted 动作提升为成功。

独立任务判读器重建原始遥测，并核验实际目标、唯一 UUID、动作/保持时钟、
包络样本、已确认场景归属和完整预留/恢复顺序。只有静止零前馈证据及动作终态
均已确认后，才能恢复原 +/-20 N PID 夹限；仍在保持或结果未明时保留 +/-17 N
余量，直到独占 SDK Stop。启动时的 `WAITING` 发布不是终态，不结束会话；
只有任务 `SUCCESS` 或 `FAILED` 才允许进入该清理事务。
CLI 除有界任务选项外，还须显式传入
`--gripper-execution-policy shared_hand_effort_execution_v2`。新的完整任务物理
验证、停止验证、原生执行对齐及正式验收仍待完成；单元测试和空夹爪 SDK 观察
不能证明物体抓取可靠性。

控制器状态顺序冲突会保留前一帧和当前原始消息、两个接收时刻、ROS 观察时刻及
失败前模式；非有限原始字段明确标记，不替换为零。失败会话只记录第一对冲突，
避免反复堆积。倒序或同一时间戳的数据变化仍直接拒绝；诊断信息本身不能证明
重复帧无害，也不代表控制器时钟问题已修复。
