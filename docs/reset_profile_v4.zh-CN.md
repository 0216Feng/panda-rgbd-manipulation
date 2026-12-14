[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](reset_profile_v4.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](reset_profile_v4.zh-CN.md)

# 普通 Reset-v4 候选配置

`full_pose_settled_reset_v4` 选择已有完整持物位姿标定及
`shared_payload_settling_reset_v2`，不启用扰动。它是执行配置，不是产品正式版，
不改变工厂/CLI 默认值。旧 legacy、完整位姿 v2、稳定 v3 清单不变。目标仍来自
新 RGB-D 快照，持物标定/物理验证明确使用仿真位姿真值，不宣称视觉 6D 或真机验证。

当前接入随机场景运行器及共享单例判分；固定/障碍/停止运行器适配和最终发布门槛
仍是独立未完成项。不减少试验数、场景顺序、物理阈值或规划预算。普通 v4 必须
明确记录无扰动；仪器化路线、外力、实验裕量或原始失败仍不能通过。

加载 ROS/工作空间 overlay 后，从干净已提交工作区仅生成计划：

```bash
python3 scripts/run_random_regression.py --mode qualification \
  --execution-profile full_pose_settled_reset_v4 \
  --output-dir artifacts/runs/reset_v4_qualification_plan
```

只创建三来源、六任务的 UNRUN 位置，不启动 ROS；该目录不能续跑。实际执行须新目录：

```bash
python3 scripts/run_random_regression.py --mode qualification --execute \
  --execution-profile full_pose_settled_reset_v4 \
  --output-dir artifacts/runs/reset_v4_qualification_new
```

三个无动作视觉来源须全部通过并冻结后，才运行负 Y/中央 Y/正 Y 各双端任务，
每例 fresh-world。六项完整任务均须通过原判定和独立物理、回零、场景、预算、
控制器及严格清理检查。保留失败和 UNRUN，不续跑、不替换、不缩减分母。通过也
只标记 **DEVELOPMENT_PASS**，不代表正式随机门槛或发布验收。

后续正式随机批次必须保持相同干净提交/运行时，并独立重放资格资料，不能只看
绿色汇总。它先采集 30 个新来源再运行 60 项任务，每端至少 27/30、每分区至少
9/10，且无未解释控制器故障或完整性/退出失败。资格与同源大批次之间不能改源码
或提交新证据；版本化计划/输入绑定阻止借用 v3 或单次诊断资格。
