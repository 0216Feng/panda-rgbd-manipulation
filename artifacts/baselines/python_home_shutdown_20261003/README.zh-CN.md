[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# Python 独立 Home 与退出验证

2026-10-03，一次预声明的新世界 RGB-D Python 开发 smoke，源码
`a6b712cdbc5076ca9702e2dce444d7c7d1e85a2f`。物理、附件、home 和严格退出
四项分别保留、均通过；不是正式可靠性批次或受控框架对照。旧 CLI 失败及检查不变。

| 证据 | 结果 |
| --- | --- |
| 独立物理抬升 | 0.1189382092 m |
| 最终放置误差 | 0.0054818611 m |
| 最终倾角 | 0.0000443962 度 |
| 试验测量耗时 | 127.1422 秒 |
| 附件场景回读 | 66/66 匹配，覆盖抬升及下降 |
| 终态之后的关节反馈 | 1.015559 秒内 10 个完整采样 |
| 最终反馈接收年龄 | 0.090157 秒 |
| 最后三个采样的最大 home 误差 | 0.00819268 rad，门槛 0.03 rad |
| 启动/正常退出进程 | 23/23 |
| 退出信号 | 仅向 launch 父进程发送一次 SIGINT，无强制升级 |
| Gazebo 合作式 Stop | 已确认，观察到 server 正常退出 |
| 所属进程组 / 日志读取 | 没有仍存活成员 / 完整 |
| 已验证源码绑定 | 190 |

home 反馈仅在物理流水线终态消息之后收集，关节消息时间戳递增，不替换为
初始 home。缺失、陈旧、非法或不完整反馈均失败。退出期间持续收集完整 launch
日志，子进程 traceback、漏失退出、强制信号或 Stop 未确认不能被物理成功掩盖。
归档复核时，退出 sidecar 与结果文件及完整退出日志均核对一致。

这次可选运行使用原生 Gazebo 和已有 MoveIt 生命周期入口，与旧 Python CLI
检查不同。home/接收年龄的数值门槛与原生收集器相同，但 Python 额外要求终态
后三个采样；完整标准、控制器动态、接触策略、起点、感知及预算仍未匹配。
不混算批次、不排名框架。离散采样不证明连续路径无碰撞或最终速度为零。
RGB-D 保留竖直先验，Gazebo 真值参与校准/验证；正式物理、安全和干净环境门槛仍开放。

证据：[清单](archive_manifest.json)、[源码绑定](source_bindings.json)、
[软件验证](software_validation.json)、
结果、
退出记录、
退出健康、
[协议](../../../docs/python_home_shutdown.zh-CN.md)。
