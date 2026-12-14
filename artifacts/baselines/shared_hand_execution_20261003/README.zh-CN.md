[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# 公共物理夹爪执行

2026-10-03 的五轮独立开发检查，不混算成功率，不构成框架正式对照、实机
验证或稳定版验收。五份规范化记录重新核验 971 个 Git 文件绑定，并重放
各轮当时绑定源码的夹爪验收代码，后续修复不能把历史失败改标为通过。

| 检查 | 源码 | 完整门槛 | 独立物理结论 | 严格退出 |
| --- | --- | --- | --- | --- |
| Python 初始 | `e13c267` | 失败：快照准入 | 失败；未发送夹爪命令 | 通过，23/23 正常退出 |
| 原生初始 | `e13c267` | 失败：枚举映射及服务强制退出 | 通过；抬升 100.776 mm，放置误差 1.139 mm | 失败 |
| Python 有界准入 | `9b6e77e` | 失败：10 秒内快照均被拒绝 | 失败；未发送夹爪命令 | 通过，23/23 正常退出 |
| 原生有界准入 | `9b6e77e` | 通过 | 抬升 100.478 mm，放置误差 0.292 mm | 通过，17/17 正常退出 |
| Python 仿真时钟 | `245a615` | 通过 | 抬升 119.527 mm，放置误差 0.090 mm | 通过，23/23 正常退出 |

初始原生任务及物理验证实际通过，但包装器误期待状态码 1，本机
`ResultCode::SUCCEEDED` 为 4，且 Gazebo 需要强制终止；完整门槛仍保留失败。
Python 曾用系统时间检查仿真关节时间戳。新模式启动文件现明确选择仿真时间，
启动保护拒绝错误时钟域。

两次通过的检查使用相同的双手指波形：0.1 秒实测起点、2.1 秒目标，显式且
不变的路径/终点容差、4 秒终点时间容差，正常成功且错误码为零，并核对实测
终点。不覆盖力矩，不把错误转换成成功，不重试夹爪命令。整机离散夹爪检查
保持实测机械臂位姿，不修改接触许可。Python 检查 6/13/12 个样本，原生检查
7/13/11 个样本；实测起点不同导致样本数不同，并不表示任务起点已经匹配。

Python 通过证据包括 67/67 次附件回读、1.083 秒内 11 个独立 home 样本及
协作退出。原生有 1.002 秒内 10 个 home 样本、518 个物理轨迹样本，捕获的
Release 构建信息前后一致。它们是独立观测，不支持性能排名、连续碰撞证明
或严格零速度证明。

## 重新核验

```bash
python3 scripts/archive_hand_execution_checks.py \
  --capture artifacts/baselines/shared_hand_execution_20261003/capture/shared_hand_execution_python_20261003 \
  --capture artifacts/baselines/shared_hand_execution_20261003/capture/shared_hand_execution_native_20261003 \
  --capture artifacts/baselines/shared_hand_execution_20261003/capture/shared_hand_execution_python_admission_20261003 \
  --capture artifacts/baselines/shared_hand_execution_20261003/capture/shared_hand_execution_native_admission_20261003 \
  --capture artifacts/baselines/shared_hand_execution_20261003/capture/shared_hand_execution_python_simclock_20261003
```

[软件证据](software_validation.json)：1,707 个 Python 用例、94 个 Google
Test 用例及 9 个 CTest 包装检查，无失败、无跳过，共 1,810 项检查 / 1,801 个
独立用例。Python 时钟修复未改变原生 C++ 源码；日志仅格式规范化。
参见[协议](../../../docs/shared_hand_execution.zh-CN.md)与
[正式门槛](../../../docs/releases/v1.1.0-acceptance.zh-CN.md)。

下一步统一接触阶段许可及任务快照，验证取消应答和取消终态，再冻结共同起点、
IK/时间预算、轨迹重定时、恢复策略及完整标准，之后进行正式对照和故障批次。
稳定版验收仍开放。
