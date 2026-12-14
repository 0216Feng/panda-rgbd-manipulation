[English](resumable_experiments.md) | [简体中文](resumable_experiments.zh-CN.md)

# 可暂停续跑的随机实验

新固定/避障批次使用[独立可恢复入口](prospective_scene_suites.zh-CN.md)，不导入或覆盖
已完成的随机批次。

新增可选入口 `run_resumable_random_regression.py`，实现任务级暂停和续跑，不恢复
Gazebo 内存，也不从半条轨迹中间接着运动。每次尝试仍启动新世界。旧 v1 运行器、
清单和发布门槛保持不动。目前接入随机资格和随机批次，不代表所有评测入口都已支持。

## 启动与暂停

在 Ubuntu/WSL 中加载原有 ROS 和工作空间环境，并先提交干净源码。源码提交、
运行时或文件哈希变化时拒绝执行。不加 `--execute` 只生成不可变计划，不启动 ROS。

```bash
python3 scripts/run_resumable_random_regression.py \
  --mode qualification --execute \
  --output-dir artifacts/runs/resumable_qualification
```

从另一个已加载环境的终端请求默认的“当前试验完成后暂停”：

```bash
python3 scripts/run_resumable_random_regression.py \
  --output-dir artifacts/runs/resumable_qualification \
  --pause --reason "user break"
```

当前尝试会完成判分和清理，再停止派发。调度器收到 Ctrl+C/SIGTERM 也采用这一
方式，不直接杀死采集器或其独立进程组中的 ROS launch；因此可能需要等待数分钟。

元数据预检结束后、派发前会再次检查暂停请求。若暂停信号打断只读元数据子进程，
最多重查一次并记录 METADATA_RECHECK，不计为重跑试验。`--status` 单独报告真实
写锁状态，不把历史 RUNNING 标记当作调度器仍活着的证明。

需要中断当前试验而非等待正常完成时，将 `--pause` 换成 `--pause-now`。
这是调度层取消，不是机械臂急停。仅对所属采集器发出 SIGINT，
给其最多 45 秒执行原 finally 清理；超时后才按已核验进程身份有界升级清理。
发生强制清理会 HALT，不能算正常暂停或安全试验通过；不宣称真机安全或硬实时停止。

```bash
python3 scripts/run_resumable_random_regression.py \
  --output-dir artifacts/runs/resumable_qualification --status
python3 scripts/run_resumable_random_regression.py \
  --output-dir artifacts/runs/resumable_qualification --resume --execute
```

恢复会重验准确源码提交、运行时、计划、冻结输入集合、已完成/中断尝试的文件清单、
监督日志、已确认暂停请求和事件链。OS 独占锁拒绝重复调度器，计划还绑定目录
身份，不能复制到另一目录绕过锁。已记录的失败和成功
均不会重跑；恢复不能换模式、配置或资格。已完成来源不重采，所有来源完成后才派发任务。

## 中断如何计数

- 槽位包括 UNRUN、RUNNING、RECORDED、USER_INTERRUPTED，批次包括 READY、
  RUNNING、PAUSED、HALTED、COMPLETED。
- 已记录判定不可替换。立即中断且尚无生产者终态结果时，保留 USER_INTERRUPTED
  尝试和全部文件，不能补为成功或失败。
- 计划预先限定每槽位最多一次中断后重试；明确恢复时创建 `attempt_002`，不覆盖
  `attempt_001`。再次中断会耗尽该槽位的重试额度，不能悄悄丢弃或从分母删除。
- 已有生产者终态时必须判分，不能用中断隐藏它。崩溃恢复若缺少持久化的采集器
  退出/清理证据，按拒绝处理。来源、完整性、控制器故障会 HALT，不能通过恢复替换。
- 调度器意外死亡会保留 RUNNING。确认所属进程均已停止后，恢复还须明确添加
  `--acknowledge-interruption "原因"`，不自动把崩溃当成可重试暂停。
- 报告分别列固定任务槽位、来源尝试数及任务尝试数，披露所有中断。人工暂停可能受已观察行为
  影响，不保证删失无偏，也不把续跑数据说成未中断的批次。

## 正式批次与证据

新的同源 v2 资格完成后，再声明独立 v2 批次：

```bash
python3 scripts/run_resumable_random_regression.py \
  --mode cohort --execute \
  --qualification-dir artifacts/runs/resumable_qualification \
  --output-dir artifacts/runs/resumable_cohort
```

资格必须独立重放，不能只读绿色汇总。原 30 来源/60 任务顺序、每端至少 27/30、
每分区至少 9/10 不变。旧 v1 计划仅作场景、来源绑定和数值限制模板，编排语义由
v2 明确接管。`PASS_V2`、`resumable_v2_gate_passed` 与旧 v1 门槛分开；
`formal_random_gate_passed`、`old_v1_gate_awarded` 和稳定版通过仍为 false。
是否将 v2 纳入稳定发布验收，需要单独确认，不能追溯修改旧标准。

`events/*.json` 为原子发布、哈希串联的追加记录，`status.json` 只是可重建视图。
每次尝试的清单覆盖采集文件与监督日志，任务前冻结来源集合。这能检测意外变更，
不等于防御拥有完整磁盘权限的管理员重写全部记录。

采集器和子进程继承唯一会话标记；清理核对 PID 出生身份并使用 Linux pidfd，
不使用全局 `pkill`。对派发前已存在、不可读取环境的同用户系统进程，只排除其
已记录出生身份；同一次开机中新出现的不透明进程会拒绝归属验证，核验重启后
才允许新基线。子进程隔离测试不等于物理机械臂停止验证。

## 这次旧 v1 批次

```bash
python3 scripts/run_resumable_random_regression.py \
  --inspect-legacy artifacts/runs/normal_reset_v4_cohort_observed_20261025
```

这里只读审计，不自动导入或启动 ROS。原 24 项结果（23 成功、1 失败）、1 项人工
中断及 35 项 UNRUN 均保留。本实现不把它改判成完整 v2 资格，也不静默混用新旧
源码；实际复用使用单独、显式的[旧实验桥接协议](legacy_experiment_bridge.zh-CN.md)，
区分新旧执行身份与结果。今后以 v2 启动的批次可直接受控暂停续跑。

退出码：0 为计划/状态查询或完整通过，75 为 PAUSED，1 为完整失败或故障中止，
2 为准入拒绝。不能把 75 当成功，用 `&&` 自动启动下一场实验。
