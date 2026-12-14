[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](noninteractive_shutdown.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](noninteractive_shutdown.zh-CN.md)

# 程序化 Launch 退出

验证记录保留原失败源和
四个传输案例。转发修复后，三个源及六次资格任务均正常退出，其中一个任务仍
未通过独立直立放置检查。后续位姿控制开发按各自源码提交单独记录。

源采集器、原生任务采集器、严格模式 Python 任务采集器以及图/场景检查只向
自有 launch 父进程发送 SIGINT。这些入口显式使用 `ros2 launch --noninteractive`，
使 launch 将信号转发给子进程。

本机 Jazzy 的 `ros2launch/command/launch.py` 根据 `not sys.stdin.isatty()` 决定
默认非交互模式。在 `launch/actions/execute_local.py` 中，SIGINT 引起的关闭
仅在非交互上下文中转发该信号。交互模式假设终端已经通知整个前台进程组；
程序只向父进程发信号时，并没有发生这个终端行为。

隐藏的 Windows/WSL 后台进程即使重定向 stdout，stdin 仍可能是终端。观察到的
源码 faab338 源采集正确复制了日志、正常停止了 Gazebo，但其余 launch 子进程
等到 SIGTERM 才退出，该原始采集保持 FAILED。独立的实际 launch 传输矩阵使用
一个临时信号接收进程复现了差异：

| Launch 输入 | 显式选项 | 子进程收到的信号 | 严格退出 |
| --- | --- | --- | --- |
| 管道 | 无 | SIGINT | 通过 |
| PTY 终端 | 无 | launch 升级后的 SIGTERM | 失败 |
| PTY 终端 | `--noninteractive` | SIGINT | 通过 |
| 管道 | `--noninteractive` | SIGINT | 通过 |

传输检查不发送机械臂指令，不计入物理试验。修复后的采集器仍须通过新源和
物理资格，才能开始另一个完整随机批次。

该选项只影响信号转发，不禁用 ROS 话题交互或 GUI。既有 SDK Stop、自有父进程/
进程组检查、宽限时间、退出健康拒绝和物理阈值保持不变。旧 Python benchmark
路径仍采用原进程组信号清理，不添加该选项。直接启动安装态节点的探针没有
调用 ROS launch，也无需添加此标志。

后续见[随机资格](random_regression_runner.zh-CN.md)和
[正式验收计划](releases/v1.1.0-acceptance.zh-CN.md)。
