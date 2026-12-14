[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](rejected_execution_descent.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](rejected_execution_descent.zh-CN.md)

# 执行下降拒绝诊断

开发协议，2026-10-03。共享放置修复后的 Python 检查失败在实际下降第六段，
路径比例 0.500，低于 0.980。原有 `diagnose_rejected_descent` 仅诊断名义
放置前瞻，不覆盖这次实际拒绝，不能据此前瞻推断实际碰撞对。

新增独立且默认关闭的 `diagnose_execution_descent:=true` 只读观察：

- 放置下降的笛卡尔重试及恢复选择耗尽后，仅采集一次诊断，再报告原始失败。
- 冻结九个原始实测机械臂/手指关节，要求反馈墙钟接收年龄不超过 0.5 秒，不截断
  关节值、不替换为 home 或其他手指开度。读取实时场景的
  附件、世界几何、变换、padding/scaling 和允许碰撞矩阵。
- 从该起点计算一次关闭碰撞检查的端点 IK，**仅用于观察**。随后对 IK 的机械臂
  关节、原始实测手指和已采集附件进行完整机器人状态有效性检查。
- 最多三次服务调用，每次墙钟响应上限 2 秒，IK 预算 1 秒。服务不可用、非法
  输入、无 IK 解及超时均保留为诊断失败；迟到响应不能重复结束诊断。
- 不执行 IK，不发布场景修改，不改 ACM，也不把原任务失败变为成功。诊断写入
  终态任务结果及日志，以便绑定源码归档。

端点接触仅证明本次种子对应的 IK 端点在实时场景中无效，不证明所有中间采样拒绝
的原因。跨服务场景读取没有事务锁；端点有效也不代表整条路径有效。这不是安全或
正式版验收。

预声明下一项检查：提交并重建后，在默认新世界运行一次 Python RGB-D smoke，
保留既有共享候选及 35/24/35 mm 夹爪目标，原始任务结果和诊断结果均保留：

```bash
python3 scripts/run_shared_hand_python_smoke.py --diagnose-execution-descent \
  --output-dir artifacts/runs/shared_hand_python_descent_diagnostic_20261003
```

本协议不修改碰撞、接触、物理、路径比例或质量阈值。查看实际场景、附件、ACM
及接触证据之后，再决定是否适合增加阶段局部接触许可。
[共享夹爪检查](shared_hand_goals.zh-CN.md)与
[v1.1.0 门槛](releases/v1.1.0-acceptance.zh-CN.md)仍独立。

冻结 `7332df4` 的检查以路径比例 0.750 失败，端点记录桌面/载荷穿透
4.915 mm；虽选中 -20 度候选，附件旋转仍为竖直候选。实时提案回调覆盖了执行
几何，校准也没有重新发布；修复这两项缺陷，不改 ACM。
失败源码绑定观察
独立保留。预声明修复检查：新源码、独立新世界、相同选项，输出目录改为
`_authority_fix_20261003` 结尾。任何失败均保留，不混算结果、不宣告正式门槛通过。

该独立 `e82ed8e` 修复检查已通过独立物理验证：抬升 0.119311 m，放置误差
0.005060 m。原始失败观察保持不变。[修复采集](../artifacts/baselines/candidate_attachment_repair_20261003/README.zh-CN.md)
仅为一次开发 smoke，不是可靠性批次。成功阶段的实时附件回读、Python 独立
home 实测及严格退出验证仍待完成。
