# 可选控制器时钟覆盖构建

[English](controller_clock_overlay.md) | [中文](controller_clock_overlay.zh-CN.md)

这是针对 ROS Jazzy controller-manager 4.44.0 的实验性本地回移补丁，需要显式选择。
它不安装到 `/opt/ros`，不修改终端启动配置，不关闭消费者端时间戳检查，也不由默认 launch 自动启用。

仿真时，补丁使用传入的仿真步进时间计算控制器时间戳与周期；零时间参数的回退和非仿真行为保持原样。
重复输入的时间不会被人为推进。背景见[上游问题](https://github.com/ros-controls/ros2_control/issues/3683)
及[上游修复提案](https://github.com/ros-controls/ros2_control/pull/3684)。这是本地回移，不代表提案已随发行版发布。

在已加载 ROS Jazzy 的 Ubuntu/WSL 终端运行：

```bash
python3 scripts/build_controller_clock_overlay.py
python3 scripts/build_controller_clock_overlay.py --build \
  --output-dir artifacts/runs/controller_clock_overlay_v1
```

第一条仅打印计划。第二条下载固定的官方源码提交，分别构建原版和修复版库，核验动态加载路径，运行四项无运动测试。
原版只能在冻结时钟用例失败，修复版必须四项全过；ABI 依赖版本必须为 4.44.0。
日志、XML、输入哈希和成功后的 `profile.json` 保留在本地，已有目录不覆盖。
可通过 `--source-repository` 使用本地 Git 镜像，但提交哈希仍须完全匹配。
下载源码中的上游 Apache-2.0 许可证原样保留。

受控、无界面的共享夹爪开发烟雾测试可通过
`--controller-clock-profile artifacts/runs/controller_clock_overlay_v1/profile.json` 启用。
运行器核验构建输入、库哈希和测试 XML，只在隔离 launch 环境加入所选库，
并从受管 Gazebo SDK 的实时映射记录路径、设备号和 inode。该记录是关闭前观察，
不是动作互锁。默认流程及正式资格运行器不启用覆盖。
不可用覆盖构建的结果替代已有失败试验，原有碰撞、保持、路径长度和退出检查仍须通过。
本工具不授予完整任务可靠性改进结论。
