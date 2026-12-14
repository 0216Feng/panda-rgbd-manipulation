[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](README.zh-CN.md)

# 隔离传感器 Stop 候选

可选包只支持 Gazebo **8.11.0**，在 Apache-2.0 上游私有实现中声明两项修改：
增加 Stop 互斥量、以保护覆盖完整 Stop/join，另添加显著修改说明。CMake 逆转
修改和说明，检查原始源文件及头文件的准确 SHA-256 和修改位置。源码 Git blob、许可证及边界见
[UPSTREAM.json](third_party/gz_sim8/UPSTREAM.json)。

原生夹具调用完整上游 Stop 函数体，仅替换工作线程为延迟退出线程。三个原始
并发 Stop 进程须在父进程五秒上限内复现挂起；三个串行保护对照，以及无工作
线程、顺序/重复 Stop 均须正常退出。参考失败是有意保留的回归证据，不是新的
正常退出。它不是渲染世界、物理任务、完整 SDK 根因证明或可靠性批次。

WSL 构建使用纯 Linux PATH，避免选中 Windows Anaconda 的 CMake 依赖。先
source ROS，再执行：

```bash
PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  colcon build --packages-select panda_gazebo_sensors --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select panda_gazebo_sensors --event-handlers console_direct+
colcon test-result --test-result-base build/panda_gazebo_sensors
```

插件安装在 `lib/panda_gazebo_sensors`，**不是**默认插件目录，不添加环境 hook，
也不改变启动默认值。系统 `/opt` SDK/插件不改。启用到发布版本前须验证实际
世界选择、已加载库身份、原 Stop 期限、严格退出及完整任务回归。其他 Gazebo
版本在配置阶段明确拒绝。

## 可选的周期渲染延后

只有在构建时显式设置
`-DPANDA_SERIALIZED_SENSOR_BOUNDED_RENDER_DEFERRAL=ON` 的串行保护插件，
才会在上一帧仍在渲染时延后周期相机任务。请使用干净构建目录；若要恢复默认实现，
显式设置为 `OFF` 并重建。此策略保留 ECM 场景同步和原触发时间，到 20 个仿真毫秒
时仍走原等待路径。仿真暂停、强制或外部触发、待创建传感器和电量处理维持原行为。

可选构建与时序观测库共用同一策略，但不写逐步跟踪。实验记录须绑定实际安装库的
指纹。调度策略和 Stop 测试夹具不能代替该运行时的全新端到端资格验证。
