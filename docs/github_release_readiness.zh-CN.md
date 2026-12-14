[English](github_release_readiness.md) · [简体中文](github_release_readiness.zh-CN.md)

# GitHub 发版验收

## v1.1.0

2026 年 12 月 15 日发布。七项仿真门槛已关闭。固定、随机、避障共 140 次抓放通过，另有 20 项运动中停止通过。规划消融 65/90 有解，未证明自定义目标带来性能收益。

[发版说明](releases/v1.1.0.zh-CN.md) · [复现](reproduction.zh-CN.md) · [七项验收](releases/v1.1.0-status.json) · [完整结果](../artifacts/baselines/v1.1.0/README.zh-CN.md)

同版资格为 16/16。正式判定要求每端固定至少 9/10，随机至少 27/30 且各布局至少 9/10，三类障碍各至少 9/10，停止全部 10/10。实测两端各项均为满分。全部采集和执行共 240 个独立进程范围。原始回执均在本地保存，公开报告只提供派生数据，不能替代原始记录重放。

独立系统共享 Windows 主机和 WSL 内核。四个软件包在 Ubuntu 24.04.5 上重新构建，8,682 项通过，六节点安装图及空世界 SDK 退出通过。公开仓库的 CI 独立检查软件行为。
