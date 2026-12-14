[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](owned_execute_trajectory.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](owned_execute_trajectory.zh-CN.md)

# 自有 ExecuteTrajectory 能力

独立开发矩阵保留旧失败，
验证一次修复后的运动手臂停止及一次正常物理/回零/正常退出，不是正式故障批次。

owned_execute_trajectory:=true 显式启用、默认关闭，只替换旧 ExecuteTrajectory
能力，不替换规划、审计、重定时、控制器选择或 MoveIt 轨迹执行管理器 TEM。
使用生命周期安全入口及单 TEM 所有者隔离配置。其他能力仍存在，尚未实现或
认证跨能力仲裁，不可并发运行外部其他执行命令。

失败物理探针未及时收到取消确认，原动作返回 SUCCEEDED。
[2.12.4 上游实现](https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/move_group/src/default_capabilities/execute_trajectory_action_capability.cpp)
使用互斥组并在执行中同步等待，取消未接入停止/CANCELED。这与现象一致，
不证明安装二进制与标签源码逐字节一致。

新服务保留一个目标、拒绝重叠，调用 TEM 异步执行。完成只更新弱会话，不捕获
已销毁能力。取消核对当前 UUID，不等待轨迹完成就返回 ACCEPT，墙钟定时器
只请求一次 TEM 停止。实际 PREEMPTED 且目标处于取消中才发布 CANCELED；取消
后仍成功则 ABORTED/控制失败，不伪造取消证明。错误 UUID 不能通过该服务停止
当前目标。不使用游离线程、自制轨迹引擎、放宽碰撞权限或强制成功退出。

TEM 停止仍是 SDK 调用，不是硬实时抢占。客户端保留接受/结果 5/60 秒和取消
5+5 秒期限，缺确认就联锁任务。析构停止准入执行并释放服务；复用原插件库
保护，不修改固定源码身份。

真实 ROS 测试覆盖重叠、自有 UUID/CANCELED、错误 UUID、取消后成功拒绝、
管理器不可用和推送失败，后端受控，不是物理机械臂。独立[运动手臂协议](arm_motion_cancellation.zh-CN.md)
检查 Gazebo 行为和有限停稳，保留全部失败/源码身份。不宣称真机、急停、
多客户端安全或正式认证。
