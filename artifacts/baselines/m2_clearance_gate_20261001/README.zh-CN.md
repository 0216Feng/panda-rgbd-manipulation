[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# 实测抓取间隙检查点

最终运行源码：`37a3013cf8deb0ec3c362f844915b52d53b58277`。
这是有界修复与回归检查点，**不是 M2 正式验收**。

## 验证范围

`--min-obstacle-clearance-m` 为可选门槛，默认仍为 0 m，保持兼容。正值要求启用
候选预验证，并提供有限的实测评分证据；严格选择与恢复选择都必须满足门槛。
测量覆盖候选预抓取前缀与接触接近路径，并按配置排除物体（含桌面），不代表完整
带载转运均具备 5 mm 裕量，也不代表工业安全认证。

替代接近分支必须重新检查碰撞与间隙后才能选用；旧拒绝标记不能污染新分支。
`clearance_validation_history` 与 `approach_rejection_reason` 保留过程诊断。
评分证据缺失仍会停止任务，不以恢复流程绕过。

## 独立批次

| 批次 | 结果 | 源码 | 含义 |
| --- | ---: | --- | --- |
| `positive5mm` | 完整规划 1/1 | `08125f1` | 精确 SDF 正 Y，虚拟手指 |
| `three_scenarios5mm` | 完整规划 3/3 | `08125f1` | 精确中央、正 Y、负 Y |
| `rgbd5mm` | 物理 1/1 | `08125f1` | 独立默认/简化场景，RGB-D |
| `rejection1m` | 0/1，预期拒绝 | `08125f1` | 不可满足门槛，暴露原因被覆盖 |
| `early_prune_three_scenarios` | 完整规划 2/3 | `87f4941` | 立即剪枝阻止中央替代分支搜索，未采用 |
| `remeasured_three_scenarios5mm` | 完整规划 3/3 | `37a3013` | 最终精确场景回归，保留分支历史 |
| `remeasured_rejection1m` | 0/1，预期拒绝 | `37a3013` | 九个已评分候选拒绝，保留原始原因 |
| `remeasured_rgbd5mm` | 物理 1/1 | `37a3013` | 最终独立 RGB-D 默认/简化场景回归 |

最终三场景选中接近路径间隙为 **30.75 / 6.14 / 28.58 mm**，均完成释放、撤离和
虚拟回 home，每次包含四次全机器人手指扫掠检查。这些精确 SDF 批次没有物理
执行轨迹。3/3 的 Wilson 95% 区间为 43.9%-100%，不能作为可靠性保证。
每批保留原始 JSONL/CSV 与生成图表，源码和输入不同的批次不混算。

较早启用评分的 `rgbd5mm` 物理回归独立测得抬升 127.42 mm、放置误差 2.20 mm、
直立释放，感知平均误差 3.26 mm，耗时 130.3 s，选中接近间隙 11.05 mm。
这仅为**默认/简化**场景 1/1，不是精确 SDF 或 MTC 物理验证。观察节点的汇总
包含候选和诊断轨迹，不能将其累加路径长度当作实际执行路径长度。

最终源码 `remeasured_rgbd5mm` 独立通过，**抬升 128.66 mm、放置误差 0.99 mm**，
感知平均误差 3.26 mm，耗时 131.3 s；选中 -90 度姿态的接近间隙为 11.67 mm。
仍仅为 1/1（Wilson 95% 20.7%-100%），不是固定/随机/障碍正式验收批次。
最终 1 m 负对照记录九个间隙不足的已评分候选，不选用任何候选，只完成场景就绪
与虚拟开爪后停止。全部 **16 份清单 / 2011 个文件绑定**均与对应 Git 源码一致。

`prior_physical/` 保留 `141ef71` 的独立 TCP 探针：合成输入 1/1、RGB-D 1/1、
正 Y RGB-D 3/3，均未开启显式间隙门槛，不能作为新门槛的同源码对照。
较早 TCP/俯仰失败仍保留在 [TCP 检查点](../m2_tcp_branch_diagnostic_20260927/README.zh-CN.md)。

## 复现与证据

构建两个包并加载 install 后运行：

```bash
python3 scripts/run_grasp_candidate_benchmark.py \
  --trials 3 --challenge-obstacles --scene-profile gazebo_world \
  --grasp-height-offset 0.115 --grasp-pitch-offset-deg -20 \
  --full-pipeline-plan-only --validate-virtual-gripper \
  --initial-finger-position 0.024 --gripper-open-position 0.035 \
  --min-obstacle-clearance-m 0.005 --timeout-s 240 \
  --output-dir artifacts/runs/my_clearance_regression
python3 artifacts/baselines/m2_clearance_gate_20261001/verify_source_bindings.py
```

最终运行源码的软件测试为 **613** 项 colcon 汇总（598 项 pytest、13 项 gtest、
2 项 CTest 报告），无错误/失败/跳过，保留测试 XML。独立 `08125f1` 安装态合成
节点链与 C++ 遥测通过，但 SIGINT 清理出现 KeyboardInterrupt 退出与
`scene_manager` 重复 shutdown；**尚未验证干净退出**，保留脱敏原始日志。

精选日志和 JSONL 仅将仓库/用户目录前缀替换为 `<repo>` / `<home>`，原始忽略目录
仍在本地；源码绑定按 Git blob 核对，不以当前工作树替代原提交。

待完成：任务策略一致的重复/扰动 Python/MTC 对照、MTC 传感器输入和控制器实际
执行、自定义规划贡献、干净退出与冻结的正式版验收批次。
