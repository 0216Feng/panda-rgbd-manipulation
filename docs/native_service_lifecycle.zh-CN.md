[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_service_lifecycle.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](native_service_lifecycle.zh-CN.md)

# 原生服务生命周期

这是默认关闭的开发期退出修复，不改变运动规划或物理成功阈值，不将 v1.1.0 提升为正式版。

## 已观察故障与范围

已安装 MoveIt 2.12.4 入口退出时在 `rclcpp::Executor::~Executor()` 中崩溃。
初版入口修复的独立 GDB 运行进一步暴露了控制器管理器节点析构中的
`rclcpp::CallbackGroup::~CallbackGroup()` 崩溃。两次任务物理执行成功，但严格
退出失败。原始失败保留源码绑定，不与后续健康运行混算。上游也有相关报告；
本项目基于本地 GDB 定位，不假设所有上游报告的根因相同。
见[上游报告](https://github.com/moveit/moveit2/issues/3680)。

扩展本地诊断进一步定位主节点故障：过期服务控制块保留的 vtable 地址
`0x7fffe04802e0` 落在记录的 `libsequence_capability.so` 映射范围内（基址
`0x7fffe044d000`、大小 `0x34978`）；动态加载器记录显示该库在节点回调组之前
卸载。地址仅属于本次诊断，不是可移植常量。初版只保护默认能力库，漏了启用的
Pilz 序列能力。修复复用原有能力选择循环，包含全局/规划流水线追加项和禁用项，
不关闭 Pilz，也不替换能力选择逻辑。原始诊断见后续保留证据。

`move_group_lifecycle` 保留 BSD-3-Clause 许可的 MoveIt 2.12.4 入口，只调整
Executor 声明顺序并增加实际启用的能力（包括配置额外加载的能力）、已配置
规划器、请求/响应适配器及控制器
插件库加载期守卫。
守卫比相关节点和执行器存活
更久，随后正常卸载。不使用 `_Exit`、进程生命周期泄漏、压制崩溃处理、修改
规划器或替换系统库。来源文件保留上游 URL/哈希，测试会重建并校验原始源码。
编译限制为 MoveIt 2.12.4；其他版本须先审查适配，或使用
`-DPANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX=OFF` 禁用该目标。禁用后不能运行原生
服务路径，须重新构建经过审查的受支持入口。

间隙服务显式释放监视器，打破共享节点所有权循环。Headless 仿真可使用官方
[`GzServer` 入口](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_sim/launch/gz_server.launch.py)，
避开 shell/Ruby 包装层。保留任务终态证据后，脚本仅在自己的隔离
`GZ_PARTITION` 中向 `/server_control` 发送有界 `stop: true` 请求，要求明确
确认，最多等待五秒正常退出，再停止 launch 父进程。这是任务后的协作退出，
不是运动急停。超时或信号升级仍不能通过严格健康门槛。

## 复现

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation_cpp panda_manipulation
source install/setup.bash
python3 scripts/run_mtc_gazebo_smoke.py --native-services --require-clean-shutdown \
  --output-dir artifacts/runs/mtc_native_services/my_smoke
```

不传 `--native-services` 时，原有服务路径保持不变。原生 server 路径仅用于
headless；GUI 仍使用原 CLI 路径，不能凭 headless 结果声称 GUI 已健康。
显式增加 `--debug-move-group` 可运行 GDB 诊断，保留被调试进程失败状态，记录
更长的诊断退出预算，不属于发布批次。

`result.json` 分开报告物理执行和退出健康。健康要求每个启动进程正常结束，
没有原生崩溃、堆栈或插件卸载标记，没有未解释的信号升级；原生服务还须确认
协作停止。干净环境复现、更广的物理安全回归和
[v1.1.0 正式门槛](releases/v1.1.0-acceptance.zh-CN.md)仍需独立验收。

[保留证据](../artifacts/baselines/m2_native_lifecycle_20261001/README.zh-CN.md)
包含九次严格探索失败、独立最终烟测及三次冻结复测，每次复测 17/17 进程正常
结束。这些仍是小样本开发批次，不是正式发版验收。
