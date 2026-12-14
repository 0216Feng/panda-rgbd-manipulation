[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](THIRD_PARTY_NOTICES.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](THIRD_PARTY_NOTICES.zh-CN.md)

# 第三方声明

## MoveIt Resources Panda 模型

`src/panda_manipulation/urdf/panda_balanced.urdf.xacro` 派生自
[MoveIt Resources](https://github.com/moveit/moveit_resources) 的
`panda_description` 模型（ROS2 包使用 `ros2` 分支），许可为 Apache-2.0。
本地修改将右手指惯性质量调整为与左手指一致，用于仿真/控制集成；源码保留来源
及修改说明。许可全文位于 [LICENSES/Apache-2.0.txt](LICENSES/Apache-2.0.txt)。
模型网格未复制到本仓库，Xacro 在运行时引用单独安装的
`moveit_resources_panda_description` 包。

## MoveIt 2.12.4 MoveGroup 入口

`src/panda_manipulation_cpp/third_party/moveit2/move_group.cpp` 是
[上游入口](https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/move_group/src/move_group.cpp)
的局部修改版本。Copyright (c) 2012, Willow Garage, Inc. All rights reserved。
BSD-3-Clause 版权声明、再分发条件与免责声明完整保留在源码头部，并随来源文件
一起安装到包的 share 目录。`third_party/moveit2/provenance.json` 记录上游 SHA-256
及本地生命周期修改，测试会重建并校验原始文件。该派生文件不改用 MIT 许可，
也不表示上游背书。运行路径须显式启用，见
[生命周期说明](docs/native_service_lifecycle.zh-CN.md)。

## Gazebo 8.11.0 Sensors Stop 候选

`src/panda_gazebo_sensors/third_party/gz_sim8/Sensors.cc`、`Sensors.hh` 派生自
[Gazebo Sensors](https://github.com/gazebosim/gz-sim/tree/gz-sim8_8.11.0/src/systems/sensors)，
Copyright (C) 2018 Open Source Robotics Foundation，Apache-2.0。原始许可头、
显著本地修改说明、上游 LICENSE 和
[blob 来源](src/panda_gazebo_sensors/third_party/gz_sim8/UPSTREAM.json)随包安装。
只修改 Stop 串行保护并添加说明；CMake 重建上游源码并验证准确修改位置。
该派生不改用 MIT 许可，不表示上游背书，安装于默认插件搜索路径之外，不自动
启用。见[候选边界](src/panda_gazebo_sensors/README.zh-CN.md)。

ROS2、MoveIt2、Gazebo、OpenCV、OMPL 等独立安装的依赖保留各自上游许可，
不会因为本项目使用 MIT 许可而重新授权。
