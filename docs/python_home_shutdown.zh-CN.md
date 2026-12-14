[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](python_home_shutdown.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](python_home_shutdown.zh-CN.md)

# Python Home 与退出证据

2026-10-03 预声明开发协议。默认 benchmark 行为不变。新增两个可选检查补充
独立物理验证及成功阶段附件回读，不替代它们。

`observe_home_feedback:=true` 启动独立只读节点，忽略任务终态前的关节反馈。
物理流水线终态后观察一墙钟秒，完成时间超过两秒则失败。要求至少三个完整、
有限的机械臂/手指采样，跨越 0.2 秒，关节消息时间戳递增，最新接收年龄不超过
0.5 秒，最后三个机械臂采样均距原生收集器相同的七关节 home 不超过 0.03 rad。
不替换为初始/home 状态，不发送执行命令。反馈缺失、陈旧、非法、非物理执行
或任务失败均失败关闭。这不证明关节速度完全稳定，也不是每段运动终点的独立验证。

`--require-clean-shutdown` 使用已有原生 Gazebo server 及独立 MoveIt 生命周期
入口，不改控制器或规划门槛。合作式 `/server_control` Stop 和仅向 launch 父进程
发送 SIGINT 期间持续保存日志，然后核对所有已启动子进程正常退出、launch
退出码为零、没有仍存活的所属进程组或错误标记、Stop 明确返回 `data: true`，
以及日志读取完整。强制升级信号、证据缺失或读取失败均保留为失败。源码指纹
包含复用的原生退出辅助代码，不追溯重分类旧 CLI 运行。

提交并重建后，在默认新世界运行一次 RGB-D 检查，保留共享候选、夹爪目标及
既有安全/质量门槛：

```bash
python3 scripts/run_shared_hand_python_smoke.py --diagnose-execution-descent \
  --observe-attachment-readback --observe-home-feedback --require-clean-shutdown \
  --output-dir artifacts/runs/shared_hand_python_home_shutdown_20261003
```

物理、附件、home 实测和退出结论分别保存，包含任何失败。这次可选 server/
生命周期后端与旧 Python smoke 不同，不混算可靠性，也不视为受控 Python/MTC
对照。公共输入、动态/接触策略/预算、正式物理/安全和干净环境门槛仍未关闭。
真正完成正式版后才规划下一正式版验收，smoke 或 RC 不触发正式版交接。

冻结 `a6b712c` 的检查已通过四项观察：抬升 0.118938 m、放置误差 0.005482 m、
66 次附件回读匹配、10 个终态后关节采样及 23/23 个进程正常退出，没有强制退出。
见[独立源码绑定归档](../artifacts/baselines/python_home_shutdown_20261003/README.zh-CN.md)。
这补齐单次 smoke 的收集前置条件，不代表正式门槛通过。

## 原生采样一致性

2026-10-03 预声明下一开发检查。原生执行 runner 可通过
`--observe-home-feedback` 显式启用，复用上面的同一 `HomeFeedback` 引擎与
存档合同，忽略终态前反馈，在等待可能较迟的物理验证结果之前冻结窗口。
原生终态必须同时声明请求了执行且实际执行，才可作为物理输入。
`home_feedback.json` 保存原始采样，必须与结果中的证据相同。
旧记录仍保留单样本验收范围，不追溯晋升。

```bash
python3 scripts/run_mtc_gazebo_smoke.py \
  --native-services --require-clean-shutdown --observe-home-feedback \
  --grasp-candidate-policy shared_palm_v1 \
  --gripper-command-policy shared_hand_goals_v1 \
  --output-dir artifacts/runs/shared_hand_native_home_20261003
```

先提交源码并重建，再运行这一全新世界检查。协议本身不是通过结果。
home 采样一致不代表控制器动态、接触策略或其他完整任务输入已经匹配。
不能与先前的 Python smoke 混算成功率，也不能据此做框架可靠性或耗时排名。

冻结 `25e8177` 的原生检查已通过物理验证、1.002120 秒内的十个终态后采样和
17/17 个进程正常退出。规范化原生窗口存档
再次复核 191 项源码绑定。这确认了一项公共收集门槛，不是配对试验或正式验收。
