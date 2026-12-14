[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# 夹爪所有权取消开发证据

三次独立取消尝试分别绑定各自源码。三次任务和物理实验均按注入故障要求保持 **FAILED**。仅最后一次取消探针通过；早期失败不重新分类，也不合并为可靠性成功率。

| 尝试 / 源码 | 取消探针 | 保留原因 |
| --- | --- | --- |
| 首次 / `5c7287b` | FAILED | 最初验证器拒绝生成消息的 NumPy UUID 字节 |
| UUID 修复 / `94c16bd` | FAILED | 固定墙钟延迟未证明足够的手指物理运动 |
| 实测触发 / `b63e084` | SUCCESS | 任务按预期失败；目标所有权取消及独立停稳通过 |

最终触发前观测双指位移 0.5180 / 0.5179 mm；所拥有 UUID 的取消应答耗时 0.883 ms，再过 49.025 ms 获得取消终态。独立终态后窗口为 1.0585 秒、10 个时间戳递增样本，原有速度、位移、新鲜度和物理运动门槛均通过。每轮 launch 均 22/22 进程正常退出。这些观测不证明持续安全或硬件停止行为。

**另行正常抓取回归**见 [positive/archive_manifest.json](positive/archive_manifest.json)：完整门槛通过，抬升 119.192 mm、放置误差 5.873 mm、物体保持直立、三次严格夹爪目标、64 次附件回读通过、10 个任务结束后的 home 样本、23/23 进程正常退出。这只是一次开发 smoke，不是正式可靠性或 Python/MTC 对比。

取消源码绑定 **599** 项，正常抓取源码绑定 **200** 项。冻结的本仓库 Git 验证器从原始日志和附属记录重算历史结果。归档脱敏机器路径，不改变测量或失败。

```bash
python3 scripts/archive_hand_cancel_checks.py \
  --capture artifacts/baselines/shared_hand_cancel_20261004/capture/shared_hand_cancel_20261004 \
  --capture artifacts/baselines/shared_hand_cancel_20261004/capture/shared_hand_cancel_uuid_20261004 \
  --capture artifacts/baselines/shared_hand_cancel_20261004/capture/shared_hand_cancel_motion_20261004
python3 scripts/archive_hand_execution_checks.py \
  --capture artifacts/baselines/shared_hand_cancel_20261004/positive/capture/shared_hand_cancel_positive_20261004
```

软件检查：1,782 项 Python、94 项 Google Test 和 9 个 CTest 包装检查通过，无跳过/失败（1,885 项检查、1,876 个独立测试）。C++ 源码与 rc.17 相同，CTest 复跑现有 Release 构建。见 [software_validation.json](software_validation.json)、[协议](../../../docs/shared_hand_cancellation.zh-CN.md)与[正式门槛](../../../docs/releases/v1.1.0-acceptance.zh-CN.md)。

原生侧 UUID 取消对齐、代表性超时/拒绝/延迟接受故障批次、接触与附件所有权、共享快照和任务设置、完整任务受控比较、正式物理批次及干净 Ubuntu 复现仍待完成。不宣称上传或正式版晋级。
