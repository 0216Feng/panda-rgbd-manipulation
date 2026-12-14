[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# 精确状态缓存诊断 V1

**优化结果为负，缓存继续默认关闭。**
运行源码：`f858a0ee296a60a3003a551a8abf9637536f24c1`。
[预声明协议](../../../docs/protocols/conditioning_cache_ablation_v1.zh-CN.md)覆盖两任务、
三种子、两容量，交替顺序平衡。两模式的 RRTstar 均启用自定义目标，碰撞检查、
目标、阶段终点、每阶段 3 秒及任务 14 秒预算保持不变；没有重试、回退、量化或
碰撞/审计缓存。这里是固定关节空间三阶段规划，不是完整物理抓取放置任务。

## 全部尝试结果

| 指标 | 不缓存（0） | 精确 LRU（8192） |
|---|---:|---:|
| 尝试数 | 6 | 6 |
| 通过审计的任务规划 | 1/6 | 1/6 |
| 无障碍规划 | 1/3 | 1/3 |
| 障碍规划 | 0/3 | 0/3 |
| 达到 5 mm 间隙的障碍规划 | 0/3 | 0/3 |
| 类型化规划报告 | 15 | 15 |
| 指标调用数 | 2,315,490 | 2,351,215 |
| 未缓存计算尝试数 | 2,315,490 | 2,168,525 |
| 缓存命中 | 0 | 182,690 |
| 命中率 | 0% | 7.77% |
| 缓存淘汰 | 0 | 2,045,645 |
| 抽样独立重算 | 0 | 706 |
| 数值一致性失败 | 0 | 0 |

两模式都只有无障碍种子 42 通过。无障碍种子 71、103 在回 home 失败（每模式
两次）；障碍三种子均在转运失败（每模式三次）。**全部十次失败独立保留。**
每组 1/6 的条件 Wilson 95% 区间约为 3.0%-56.4%；六个选定任务不能证明普遍可靠性。

![全部尝试的规划结果与缓存命中率](figures/outcomes.png)

共有 **15/18 对阶段调用**可比较，包含失败任务的调用。障碍失败没有进入最终
阶段，三对缺失不能计为零耗时。单次指标调用平均耗时的相对降低中位数为
**-3.4112%**，负值表示更慢。预声明诊断目标要求全部 18 对、至少降低 25%，
且规划成功率不能下降。本次覆盖和耗时门槛都未通过；成功率下降为零。

![包含失败任务的配对调用计时](figures/matched_timing.png)

指标计时包含缓存查询、状态转换/更新、Jacobian 和 SVD；一致性重算计入耗时，
但与主要计算次数分开计数。嵌套/多线程计时不能相加，也不是 CPU 利用率。墙钟
预算下搜索采样状态可能不同，所以配对均值只是诊断，不是孤立 SVD 基准或因果
性能估计。低命中率与大量淘汰符合复用不足的表现，但不能据此确定单一原因。

## 证据与边界

- [全部观测和失败](capture/measurements.json)、[汇总](capture/summary.json)、
  [每次调用 CSV](callback_measurements.csv)、[源码/模型/依赖快照](capture/study_manifest.json)。
- [329 项 Git 绑定](source_bindings.json)、[原始文件哈希](archive_manifest.json)、
  [图表哈希与来源](figures/plot_manifest.json)；全部原生和工作进程日志保留。
- 核验工具重新计算观测与汇总，核对源码/安装产物/模型、配对场景与起终点，
  将任务内容与原生日志匹配，并要求 launch 所有权记录已退出。本次没有证据或
  原生生命周期故障。归档仅脱敏机器根路径、格式化 JSON、清理日志行尾空白，
  数值与成功/失败结果不变。
- [运行前软件检查](../../../docs/protocols/conditioning_cache_ablation_v1-software.json)：
  934 项 pytest、61 项 Google Test、6 个包装检查（995 个独立用例、1,001 项检查）。
  [打包检查](packaging_checks.json)通过 966 项 pytest、61 项 Google Test、6 个包装
  检查（1,027 个独立用例、1,033 项检查）。载荷单元夹具不依赖 Docker 排除的
  日志；原生日志由归档 CLI 另行重新核验。不宣称新容器复现通过。

本批与之前[90 轮算法研究](../m2_conditioning_ablation_v1_20261001/README.zh-CN.md)及
[六轮回调剖析](../m2_conditioning_callback_profile_v1_20261001/README.zh-CN.md)独立，
不合并统计。不宣称普遍提升、干净环境复现、物理或正式版验收通过。原有算法
改进及 [v1.1.0 正式门槛](../../../docs/releases/v1.1.0-acceptance.zh-CN.md)保持未完成。
本开发归档不产生新的发布标签。

## 下一项决策

不回溯调整本批参数，也不在正常演示启用缓存。下一步检查重复 RobotState 拷贝
和动态 Jacobian/SVD 分配；先证明语义/数值一致及并发状态隔离，再选择优化并
冻结新配对协议。规划和安全预算保持不变，本负基线独立保留。计时改善本身不能
通过完整任务、框架受控对照或物理验收。

在已 source 的工作区独立复核：

```bash
python3 -c 'import sys; from pathlib import Path; sys.path.insert(0, "scripts"); from archive_conditioning_cache_ablation import verify; result = verify(Path("artifacts/baselines/m2_conditioning_cache_ablation_v1_20261002/capture")); print(len(result[3]), "Git bindings verified")'
```
