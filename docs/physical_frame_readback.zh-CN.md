[English](physical_frame_readback.md) | [简体中文](physical_frame_readback.zh-CN.md)

# 物理坐标回读

`scripts/audit_gazebo_frames.py` 是面向 Gazebo Harmonic / ROS 2 Jazzy 的离线诊断。
输入为原始 `gz.msgs.Scene` 文本响应、`/world/panda_table/pose/info` 的连续
`gz.msgs.Pose_V` JSON 消息和实际生成的 URDF。不发送机械臂、夹爪、场景、位姿、
外力或时钟命令。

Gazebo 位姿相对父实体，并非全部是世界坐标。工具按实体 ID 和名称绑定 Scene
层级，在同一带时间戳消息内组合父子变换，拒绝重复、缺失、改名实体、非法位姿和
不递增时钟。参见 [Gazebo 8 官方实现](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/scene_broadcaster/SceneBroadcaster.cc)。

对于仿真固定连杆合并后不存在的 URDF 坐标，只能沿固定关节从物理祖先还原。
报告保留祖先名称，并标记夹爪或基座是否为刚性派生坐标；不使用关节 FK 构造这些
物理坐标。这不等于真实硬件测量，也不能证明夹持接触成立。

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/audit_gazebo_frames.py --scene /path/to/scene_info.pbtxt \
  --poses /path/to/poses.json --urdf /path/to/spawned_robot.urdf \
  --output /path/to/new_frame_report.json
```

输出必须是新文件，不修改输入。报告包含输入哈希、仿真时间戳、世界系基座/夹爪/
物体位姿，以及基座到夹爪、夹爪到物体的变换。每份输入上限 32 MiB、位姿帧上限
4096；超限拒绝，不静默截断后判为通过。

坐标还原成功不等于抓取或资格通过。与 FK 比较还须单独声明关节时间对齐容差。
初次静止诊断的 30 帧中，23 帧在 1 ms 内配对并达到数值一致；未覆盖携物、未证明
滑移、未验证手眼标定，也不关闭 v1.1 正式验收门槛。
