[English](known_terminal_recovery.md) | [简体中文](known_terminal_recovery.zh-CN.md)

# 已知终态恢复到新账本

本入口只处理[Python 模型侧车消费端缺陷](legacy_bridge_terminal_audit.zh-CN.md)的
元数据恢复，不解除原父账本的 HALTED 状态，不覆盖或执行父实验。它不是完整性/
控制器故障的通用豁免，也不是轨迹中途恢复或硬件急停逻辑。

## 准入

停止的父实验必须准确包含 25 条封存记录、第 26 槽位已知 Python 终态，以及 34 个
原 UNRUN 槽位。准确的消费端异常、采集器 SUCCESS、退出码 0 和正常清理必须一致。
所有封存结果保持原判，包括原失败与中断尝试。原生模型侧车仍然必需；Python 的
包内资源核验不冒充原生运行时模型观察。

要求已有的干净源码审计和新的独立重判同时通过。审计代码哈希必须与其 Git 对象及
当前文件匹配，非易变审计字段必须一致。登记的执行/判读文件、包内网格、编译运行
身份、冻结输入及数值门槛必须保持一致。新审计绑定实际新执行 commit。进程归属未知、
脏源码、数据变化或其他 HALTED 原因均拒绝准入。

新计划同时保存两次审计、原父计划/事件链及各自源码身份。导入持有原写入锁，将完整
父目录逐字节复制到 `parent/` 下核验，并仅向**新**账本追加显式导入事件。复制父数据
使用只读解码器，写入/控制/执行方法均禁用；普通 v1/v2/bridge 读入器也不能借目录
别名执行这个副本。

## 使用

先提交源码，再在已加载 ROS 和工作区环境的 Ubuntu/WSL 终端导入。该命令只导入数据；
不加 `--import-data` 只做准入检查，不复制也不执行：

```bash
python3 scripts/run_known_terminal_recovery.py \
  --parent-dir artifacts/runs/legacy_bridge_continuation_20261028 \
  --audit-file artifacts/runs/bridge_terminal_audit_clean_20261028/audit.json \
  --output-dir artifacts/runs/known_terminal_recovered_20261028 --import-data
```

输出必须是新的忽略目录，与父实验、审计、原批次/qualification、暂停证据均不重叠。
已有目录不覆盖。失败的部分导入不可执行，不得通过修改证据来“修成通过”或替换结果。

物理执行必须单独调用：

```bash
python3 scripts/run_known_terminal_recovery.py \
  --output-dir artifacts/runs/known_terminal_recovered_20261028 --resume --execute
```

派发前独立重判复制的来源、qualification、封存续跑结果和已有终态，重新核验当前干净
源码/运行身份、父清单、新尝试、版本关联及事件链。保留原采集器命令和 profile，只用
相同的已验证输入版本元数据适配；新采集记录实际执行 commit，快照仍保留原输入采集
commit。

另开已加载环境的终端，用同一脚本和目录加 `--pause` 请求推荐的任务边界暂停，
`--pause-now` 取消归属本轮的采集器，`--status` 检查状态及真实写入锁。保持源码与
依赖不变再续跑。原 v2 有界清理/崩溃确认规则继续适用；退出码 75 表示 PAUSED，
不是通过，不恢复模拟器内存。

## 统计

刚导入时有 30 份导入来源、26 个已记录槽位和 27 次任务尝试，保留原中断。报告分列
24 条原记录、1 条封存续跑结果、1 条已有终态重判恢复。第 26 轮不会新增物理尝试。
下一项必须是第一个原 UNRUN，不是失败项或已完成项。

余下 34 槽位使用新尝试目录。如无后续中断，完整账本为 60 槽位、61 次尝试。每后端
27/30、每分层 9/10 的原门槛不变。`PASS_RECOVERED_BRIDGE` 和
`recovered_bridge_gate_passed` 单独命名，不授予旧 v1、普通 v2 或稳定版门槛。父实验
仍为 HALTED。事后干预及不同执行 commit 明示，不宣称无偏删失、重新实时采集、
框架因果排名或真机可靠性。
