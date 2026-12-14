[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# TCP 与放置分支诊断

保留开发诊断批次，不代表受控算法对照或正式验收。各次尝试的原始 CSV/JSONL、
配置与源码指纹独立保存。目录名称描述俯仰设置，不一定对应障碍场景族，具体以
配置和逐次记录为准。

| 批次 | 完整规划成功 | Git 源码 | 用途 |
| --- | ---: | --- | --- |
| `negative_pitch20` | 0/1 | `f6fbeed` | 原 TCP、-20 度俯仰，保留失败 |
| `positive_pitch20` | 0/1 | `f6fbeed` | 原 TCP、+20 度俯仰，保留失败 |
| `tcp115_negative_pitch20` | 1/1 | `745a76a` | 显式 0.115 m 抓取高度、-20 度俯仰 |
| `tcp115_three_scenarios` | 3/3 | `141ef71` | 中央、正 Y、负 Y 场景，显式虚拟手指状态 |
| `tcp115_positive_jitter` | 3/3 | `141ef71` | 固定种子正 Y 目标位置扰动 |

这些是完整链路的**仅规划**试验，没有物理抓取证据。后两批将显式虚拟状态传入
逆向放置规划，但部分选中接近路径的障碍间距约 3 mm；通过碰撞检查不代表具备
有效安全裕量。各批源码与输入不同，不能混算成功率或归因于算法可靠性提升。
物理探针及后续间隙门槛见[独立间隙检查点](../m2_clearance_gate_20261001/README.zh-CN.md)。

该检查点的 `source_bindings.json` 按 Git blob 独立核对源码。旧发布标签保持不变。
