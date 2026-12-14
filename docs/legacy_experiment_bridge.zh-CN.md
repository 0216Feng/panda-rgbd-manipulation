[English](legacy_experiment_bridge.md) | [简体中文](legacy_experiment_bridge.zh-CN.md)

# 续跑中断的 V1 实验

本迁移入口独立于普通 [v2 暂停续跑](resumable_experiments.zh-CN.md)，不改写 v1，
也不授予旧版尚未完成的正式验收。原实验已有 30 份冻结 RGB-D 输入、24 轮已记录任务
（23 成功、1 失败）、1 轮用户主动中断和 35 轮 UNRUN。原失败仍是失败；中断时留下的
不完整采集不会被补判为正常退出。

## 准入与溯源

桥接工具将完整旧实验、此前的 qualification 和显式暂停检查点复制到一个**新的**
忽略目录。导入不等于执行，检查内容包括：

- 所有原文件与暂停清单一致；逐项重新判读旧结果，包括失败以及此前 3 份输入、
  6 轮任务的 qualification。
- 历史源码清单对照原 Git 树核验，不使用今天扩大的元数据工具范围代替旧范围。
  所有登记的执行文件及 3 个原判读脚本必须与旧字节一致；当前碰撞网格也必须与
  原 package URI 对应的哈希一致。
- 编译产物、登记的依赖与传感器运行身份必须一致。旧新运行身份比较仅排除顶层
  执行 commit 和干净状态字段，随后冻结新运行身份本身。
- 每次续跑重新核验实际干净执行 commit、运行身份、源码、复制证据、碰撞资源、
  输入、事件链和单写入者锁。

新采集如实记录**新的实际执行 commit**，冻结快照保留**原输入采集 commit**。
局部适配器将核验后的输入 commit 传入原任务输入检查函数；不编辑快照、世界字节、
规划器或控制器物理逻辑。每次尝试的关联记录同时保存两个版本，随监督证据封存。
冻结输入重放不是重新进行实时视觉采集。登记项一致不能证明操作系统、GPU 调度、
物理数值结果逐位一致，也不能排除所有未登记环境差异。

## 使用方法

在已加载 ROS 和工作区环境的 Ubuntu/WSL 终端中运行，先提交桥接软件。只审计：

```bash
python3 scripts/run_legacy_random_bridge.py \
  --legacy-dir artifacts/runs/normal_reset_v4_cohort_observed_20261025 \
  --qualification-dir artifacts/runs/normal_reset_v4_qualification_observed_20261025 \
  --pause-checkpoint artifacts/runs/user_pause_20261025
```

在上述命令后追加 `--import-data --output-dir artifacts/runs/legacy_bridge_continuation`
才会复制并冻结新的桥接实验；拒绝覆盖已有目录或使用脏源码。不完整导入不能执行，
不可手改成准入通过或覆盖，应排查后另建目录。

只有单独的显式命令才启动物理仿真：

```bash
python3 scripts/run_legacy_random_bridge.py \
  --output-dir artifacts/runs/legacy_bridge_continuation --resume --execute
```

另开终端，使用同一脚本和目录，传入 `--pause` 可在当前任务完整结束后暂停；
`--pause-now` 有界取消本实验的采集器；`--status` 检查真实写入者锁。这些控制和
崩溃确认遵循 v2 工作流，不是轨迹中途恢复或硬件急停。退出码 75 表示 PAUSED，
不是验收通过。源码或运行身份变化将拒绝续跑。

## 计数与边界

原中断任务在 `attempt_002` 中重试，原部分目录保留。24 轮已记录任务全部跳过，
不会重试。完成该轮后才执行第一个原 UNRUN 槽位。每槽位最多允许一次中断后重试；
已有终态失败、完整性故障、控制器故障不得隐藏为中断或用重试替换。

如不再中断而完整跑完，将有 60 个固定任务槽位和 61 次任务尝试：24 条导入记录、
36 条新记录，以及保留的 1 次中断尝试。输入采集为导入 30、新增 0。每后端 27/30、
每分层 9/10 的原门槛不变。报告分列导入与新增，使用 `PASS_BRIDGE` 和
`bridge_aggregate_gate_passed`；`old_v1_gate_awarded`、`formal_random_gate_passed`、
`resumable_v2_gate_passed` 始终为 false。是否纳入稳定版验收需要单独决策。
用户中断可能与已观察到的行为相关，因此不宣称无偏删失或 Python/native 框架因果排名。

合成数据单测仅验证账本与适配器行为。长时间续跑前，仍需真实单轮桥接冒烟和独立判读；
软件通过或复制了 24 行，均不能证明物理成功或整项发布验收完成。

随后的 Python 续跑暴露了[消费端模型侧车契约缺陷](legacy_bridge_terminal_audit.zh-CN.md)。
对应只读终态审计不会恢复 HALTED 父账本，也不会重试已有终态的物理任务；不能与
正常暂停续跑混为一谈。
