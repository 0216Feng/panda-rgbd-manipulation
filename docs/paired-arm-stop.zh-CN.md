[English](paired-arm-stop.md) | [简体中文](paired-arm-stop.zh-CN.md)

# 双后端仿真运动停止

这是就绪诊断：先在 `fixed.nominal.01` 获取一份新的 RGB-D 输入，再让 C++ 与 Python 分别在独立、同配置的 Gazebo 世界中执行停止探针。两端都检查配置及实际观察到的 serialized SDK 传感器库。

```bash
python3 scripts/diagnostics/run_paired_arm_stop.py artifacts/runs/arm_stop_pair_example
python3 scripts/diagnostics/run_paired_arm_stop.py artifacts/runs/arm_stop_pair_example --execute
python3 scripts/diagnostics/run_paired_arm_stop.py artifacts/runs/arm_stop_pair_example --audit
```

仅取消本任务已接收且确认已发生物理运动的目标。运动、时限、停稳、场景准入和退出判据不变。独立观察器必须确认停稳，监督器必须确认进程正常退出，原任务与物理结果必须仍是 FAILED。退出证据不全不能补样或续派。这一对只算诊断，**不计正式停止槽位**，不等同真机急停，也不关闭每后端 10/10 的发版门槛。

第一轮同世界诊断的 Python 观察器失败：取消与严格退出已通过，但首个反馈时间戳快于本地仿真时钟。候选观察器单独保留被拒的入口消息；必须收到时间戳递增、未超前的新反馈才开始观测满一秒，仍受原有终态起算两秒总上限约束。有效窗口内的无效反馈仍判失败。这是只读取证的时钟准入，不重试控制器，也不放宽速度和年龄阈值。

## 资格完成后运行正式批次

```bash
S=scripts/run_moving_stop_regression.py
Q=artifacts/runs/stop_qualification
C=artifacts/runs/stop_cohort
O=artifacts/runs/qualified_obstacles_same_source
python3 "$S" --output-dir "$Q" --mode qualification --execute
python3 "$S" --output-dir "$C" --mode cohort --qualification-dir "$Q" --obstacle-qualification-dir "$O"
python3 "$S" --output-dir "$C" --resume --execute
```

`O` 必须指向同源码、同运行环境且可以独立重判的 6/6 障碍资格。停止资格使用一份新 RGB-D 输入和两端各一次停止。正式批次另采十份新输入，共二十槽；两端必须各 10/10 通过并验证进程清理。普通固定抓放和资格快照不能作为正式停止输入。用 `--pause` 请求边界暂停、`--status` 查看账本；异常中断仅在核对原目录后用原计划恢复，必要时提供 `--acknowledge-interruption "原因"`。已记录失败不能补样。
