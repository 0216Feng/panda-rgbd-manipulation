[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# 条件数感知规划消融 V1：完整实验

运行源码：`be947215d80a5f34c90d012b6df467b78f759e24`。
见[预声明协议](../../../docs/protocols/conditioning_ablation_v1.zh-CN.md)。
五个固定关节任务 × PRM/RRTstar × 原版/关闭代价对照/自定义 × 三个种子，共 90 次。
**64 次规划通过审计，没有证据错误、原生故障或工作进程超时。**
这是关节空间规划，不是物理抓取批次或正式版验收。自定义目标未达到任一改进门槛。

## 实验结果

| 规划器 | 原版 | 关闭代价的包装器对照 | 自定义目标 |
|---|---:|---:|---:|
| PRM | 15/15 | 15/15 | 15/15 |
| RRTstar | 8/15 | 8/15 | 3/15 |
| 合计 | 23/30（76.7%） | 23/30（76.7%） | 18/30（60.0%） |
| 达到 5 mm 余量的障碍规划 / 全部障碍尝试 | 3/18 | 4/18 | 5/18 |

包含失败的规划计数

相对两组参考各有 17 个配对成功样本，覆盖四个任务族和两种规划器。统一诊断代价
的中位降低比例为：相对原版 **-0.00126%**，相对对照 **-0.00805%**，均未达到
预设 5%。全部尝试的成功率降低 **16.7 个百分点**，超过允许的 10 个百分点。
配对成功分析排除了失败轨迹，不能证明整体收益；不宣称统计显著或普遍改善。
无障碍任务的代价差异接近零，对应轨迹几乎一致。

仅成功配对的代价比较
实测间隙与 5 mm 门槛
保留失败的规划管线耗时

## 失败与边界

26 次任务失败均来自 RRTstar。原版与对照各有八次转移失败，自定义模式有八次
转移和四次回起点失败。基准与镜像障碍转移在所有模式/种子中失败。自定义模式
额外失去四次无障碍回程；代价回调计算开销只是待剖析的假设，尚未证明根因。
原版规划器继续作为默认，不在看到结果后追改预算或降低质量门槛。

无碰撞但间隙不足 5 mm 的路径通过规划审计，却不通过独立的余量门槛。无障碍
间隙为不适用，不是零。每组仅三个种子，可靠性证据有限；分组 Wilson 区间、
成功样本均值/样本标准差/数量见汇总。管线时间包括适配、
重定时和审计；规划时长/加速度不是物理测量。统一 L2 诊断代价不等同于 OMPL
加权状态空间目标。仅机械臂关节任务不能证明物理手指初态、视觉或 Python/MTC
完整任务已对齐。

## 追溯与复现

保留 CSV、实验清单、
归档清单、[2,186 项源码绑定](source_bindings.json)、
全部 90 轮原生捕获和工作进程日志。源码哈希逐项核对 Git；全批次安装产物、依赖
及碰撞模型一致，配对内场景/起点/目标/阶段一致。早期探针与六轮子集单独保留。
绘图清单哈希对应归档路径/空白规范化前的原始观测，原始文件哈希仍保留。

实验后的软件检查：888 项 pytest 通过，13 份已有版本记录
及本地标签核验通过。实验中运行源码未改动，本报告不新增正式版或远程上传。

在干净且已构建的运行提交上执行协议命令。重绘需要 Python、Matplotlib/NumPy
（Ubuntu 的 `python3-matplotlib`），无需 GUI：

```bash
python3 scripts/plot_conditioning_ablation.py \
  --study artifacts/runs/conditioning_ablation_v1_full_20261001 \
  --output artifacts/runs/conditioning_figures_new
python3 scripts/archive_conditioning_ablation.py \
  --study artifacts/runs/conditioning_ablation_v1_full_20261001 \
  --figures artifacts/runs/conditioning_figures_new \
  --output artifacts/baselines/conditioning_archive_new
```

工具拒绝覆盖已有输出；归档会复核原生/CSV 结果并重算统计。图内坐标共用英文，
图注及分析提供中英文。下一步以新冻结协议剖析回调开销，保留本批负面结果，
继续原有 [v1.1.0 门槛](../../../docs/releases/v1.1.0-acceptance.zh-CN.md)。
本次没有完成任何正式版。
