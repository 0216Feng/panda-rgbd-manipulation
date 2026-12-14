[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_collision_scene.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](shared_collision_scene.zh-CN.md)

# 共享静态碰撞场景

此显式启用模式是 Python/MTC 受控比较的前置条件，本身不构成规划质量对照或物理
可靠性验证。既有 `simplified` 默认和障碍标量参数继续保留。
冻结的 rc.6 MTC 数据作为参考，不能改称当前源码的物理结果。
新的[源码绑定检查点](../artifacts/baselines/m2_shared_collision_scene_20260927/README.zh-CN.md)
保留三类精确回读、三次原生 MTC 回归、独立的三次默认场景物理回归，以及较早超时。

## 启动约定

`moveit_gazebo.launch.py` 和 `gazebo_pick.launch.py` 接受
`scene_profile:=gazebo_world`。此模式以 `world` 指定的 SDF 为碰撞几何事实来源，
场景发布器不使用障碍标量覆盖。若同时指定 `static_environment_world`，必须解析
到同一文件。Panda 安装 Xacro 与实际 MoveIt launch 共用。
不支持的旋转、相对帧、环境形状与非目标动态模型按失败关闭；范围见
[rc.6 几何边界](../artifacts/baselines/m2_mtc_gazebo_geometry_20260927/README.zh-CN.md)。

查看场景，不发送机械臂运动命令：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch panda_manipulation moveit_gazebo.launch.py \
  world:=/absolute/path/to/frozen/world.sdf \
  scene_profile:=gazebo_world include_target_collision:=true \
  run_smoke_test:=false gui:=true rviz:=true
```

`include_target_collision:=true` 只用于**静态查看**：它重复发布物体初始碰撞位姿，
不能在操作期间拥有可动载荷。执行 launch 的默认值仍为 false，由任务流水线拥有
目标碰撞更新和附着。合成感知的目标位置仍是独立 launch 参数，本模式不会暗中
修改感知；目标会移动时应使用已有相机/RGB-D 路径，或显式对齐合成位置与 SDF。

场景含 9 个盒体和 1 个无限地面平面。根据 0.72 m 安装变换，将初始 SDF 快照转换
到 `panda_link0` 坐标。地面局部偏移为零，位姿另设在基坐标 Z=-0.72 m。
这不是实时 world 状态镜像，也不替代点云/OctoMap 更新。

## 碰撞状态所有权

精确模式首次发布前读取已有碰撞许可矩阵（ACM），保留自碰撞条目，仅增加
`robot_pedestal` / `panda_link0` 安装接触对。默认等待最多 45 秒墙钟时间，
`scene_readiness_timeout_s` 必须有限且为正。只发送一次初始矩阵合并，随后几何 diff
不会用旧矩阵覆盖任务阶段的接触许可。

所有场景消息显式设置 `robot_state.is_diff=true`。更新几何不应以空完整机器人
状态替换已附着载荷；载荷所有权和释放由任务负责，不应成为场景发布的副作用。
该修正也作用于旧发布器，但未修改其碰撞尺寸或 launch 默认值。

## 独立回读

使用新的本地实验目录：

```bash
python3 scripts/check_static_scene.py \
  --scene-profile gazebo_world \
  --world artifacts/baselines/m2_mtc_gazebo_geometry_20260927/center_01/world.sdf \
  --reference-model-inputs artifacts/baselines/m2_mtc_gazebo_geometry_20260927/center_01/model_inputs.json \
  --output-dir artifacts/runs/exact_scene_center
```

探针启动隔离的无界面 Gazebo/MoveIt 图，禁用运动烟测。它回读实际 MoveIt 盒体/
平面的尺寸与全局位姿，要求完整对象集合和范围受限的安装例外，检查 `world` 下
基座 FK，并通过 move_group 参数服务获取**实时机器人描述**。
碰撞相关 URDF/关节与已安装网格哈希同所选原生 MTC 参考比较；本探针明确不比较
规划配置。

四个附着球体状态有效性请求跨越实际地面：半径 10 mm、法向中心距离 +/-50 mm
应无地面接触，+/-5 mm 应有接触。另加一个临时附件和任务 ACM 接触对，必须在
重复场景发布 2.5 秒后仍保留；随后删除附件并恢复原矩阵。这些是碰撞/所有权诊断，
不是物理抓取。服务调用共用有界试验期限，失败保留结果和本地日志。
每次尝试记录源码/world 哈希，并使用隔离 ROS domain 与 Gazebo partition。

## 未完成对照门槛

静态几何与碰撞模型相等，不等于实验公平。比较成功率、规划耗时、路径长度或
间隙前，还需匹配起始关节/手指、目标与放置位姿、候选集合、规划参数、预算和各
阶段验收阈值。在本历史几何检查点，原生 MTC 尚未执行控制器或接入实时感知候选。
后续[共享夹爪开发检查](shared_hand_goals.zh-CN.md)包含实测起点、RGB-D 和控制器
执行，受控完整任务对照仍未完成。不能只为更容易通过 MTC 而改变 Python 执行
默认；物理验收与冻结 v1.0 结果独立。
