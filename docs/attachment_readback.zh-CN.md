[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](attachment_readback.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](attachment_readback.zh-CN.md)

# 执行附件回读

2026-10-03 预声明开发协议。rc.15 修复后的物理 smoke 已通过，但尚无成功阶段
实时附件的独立回读。本观察器补齐这一证据缺口，不代表正式 v1.1.0 门槛通过。

`observe_attachment_readback:=true` 启动独立节点，默认关闭。它只订阅执行候选、
任务阶段和终态，读取 `/get_planning_scene`；不发送执行 action、场景修改或
碰撞许可。物理流水线不等待也不使用观察器结果。

- 每墙钟秒最多查询两次，最多 256 次请求；每次响应墙钟上限 2 秒，不受仿真
  暂停影响。
- 请求时冻结候选 ID、JSON 哈希、版本计数、局部变换、阶段及模式。候选/阶段
  更新后等待 0.5 秒再采样。请求期间上下文改变的记录保留为 `UNOBSERVED`，
  不计成功；迟到/重复响应不能计入。服务缺失、超时、场景非法均失败。
- 读取实际附件和 ACM，合成 `CollisionObject.pose` 及其 primitive pose，包含
  旋转。要求唯一目标箱体，尺寸 50/50/80 mm，正确 hand 坐标及 touch links，
  且世界中没有重复目标。对照执行拥有的变换，平移容差 1 微米、旋转容差
  0.00001 rad，接受等价四元数正负号。这是几何同步检查，不是物理抓取容差。
- 要求**抬升及放置下降**阶段都有独立匹配的回读，并且流水线成功。物理成功但
  回读缺失/失败仍是组合 smoke 失败；物理结果和审计结果分别保留。

提交源码、重建后，在默认新世界执行一次 Python RGB-D 检查；保留既有共享
候选、35/24/35 mm 夹爪策略及碰撞、路径比例、触觉和物理门槛：

```bash
python3 scripts/run_shared_hand_python_smoke.py --diagnose-execution-descent \
  --observe-attachment-readback \
  --output-dir artifacts/runs/shared_hand_python_attachment_readback_20261003
```

保留任何失败及全部采样。这仅为一次开发检查，不是配对框架对照或可靠性批次。
跨 topic/service 读取没有事务锁；离散采样不能证明连续路径无碰撞。Python
独立 home 实测和严格退出仍是后续独立事项，不改既有归档及 rc.15 证据。

独立 `0cacc33` 检查已通过：63/63 次回读匹配，覆盖附着、抬升、转运及下降；
独立物理抬升为 0.120010 m，放置误差 0.000456 m。三个已观察候选版本计数及
181 项 Git 文件绑定均在源码绑定归档
保留。这次单独 smoke 不支持连续路径、home 实测、严格退出或正式可靠性结论。
