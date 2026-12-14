[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioning_cache_ablation_v1.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioning_cache_ablation_v1.zh-CN.md)

# 精确状态缓存诊断 V1

[执行前检查](conditioning_cache_ablation_v1-software.json)：934 pytest、61 个
Google Test 用例及六个包装器通过（995 个独立用例 / 1,001 项检查）。两个包
构建成功，第二次构建未再出现时间偏差提示；历史 2,186/171 项源码绑定仍通过。
这些检查不证明原生收益。

2026-10-02 预声明，见[机器协议](conditioning_cache_ablation_v1.json)。保留
[90 轮负面研究](../../artifacts/baselines/m2_conditioning_ablation_v1_20261001/README.zh-CN.md)及
[回调诊断](../../artifacts/baselines/m2_conditioning_callback_profile_v1_20261001/README.zh-CN.md)。
不改变目标，不放宽碰撞，不重试或备选规划，不追改预算。

十二次独立进程：基准无障碍与此前困难的基准障碍，RRTstar 目标保持开启，原有
三个种子，缓存容量 0/8192。六个配对块的先行容量各占一半。每阶段 3 s、任务
14 s、捕获 40 s、工作进程 100 s。启动前冻结 Git 源码/协议/安装接口。

缓存默认关闭，每请求独立，有界 LRU（最大 32,768 项），64 位浮点键精确匹配，
不取整。只用于变量维度对齐的有界单自由度关节空间；请求内非组初态、模型、
末端和策略固定。非法键失败关闭，非法指标不保存。昂贵计算在锁外，并发未命中
可能重复计算。任何碰撞/路径约束结果都不进入缓存。

每 256 次命中独立重算并比较全部指标字段；不一致使请求后续失败关闭，并拒绝
成功轨迹。独立轨迹审计不使用缓存。核验项数上限、实际容量、调用数 = 命中 +
未缓存计算尝试 + 非法输入、重算次数 = floor(命中/256)、无重算差异、每次管线
调用有报告。全部尝试保留，包含规划失败、缺失证据/原生故障；全局源码/安装/
模型一致，配对场景/起点/目标/阶段一致。

指标调用时间含缓存查询，不是纯 SVD 时间；命中重算不混入未命中计算次数。
嵌套/多线程耗时不能相加或解释为 CPU 利用率。统一轨迹指标只报告通过审计的
正例，失败不是零代价。障碍另报 5 mm 余量门槛，无障碍间隙为不适用。

描述性诊断目标：十二轮数据完整有效，18 个配对管线调用均值，指标调用耗时
中位下降至少 25%，全部尝试的规划成功率不降低。配对含失败任务；采样状态
不同限制解释。它不证明统计显著、轨迹质量、普遍规划或物理效果，也不替换
原先 5% 代价/10 个百分点成功率门槛。配对调用缺失则目标失败，开发子集不能
产生通过声明。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_conditioning_cache_ablation.py \
  --output artifacts/runs/conditioning_cache_ablation_v1
```

保留所有捕获和源码绑定。软件/一致性测试只是前置条件，不证明原生性能。
M2 完整任务/框架/物理/干净复现及正式验收仍待完成。历史归档源码清单按其
冻结快照核验，不因为今天新增缓存头文件而被重新定义。
