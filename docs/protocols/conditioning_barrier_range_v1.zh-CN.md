[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioning_barrier_range_v1.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioning_barrier_range_v1.zh-CN.md)

# 障碍扩展距离诊断 V1

2026-10-03 在采集前预声明。[机器协议](conditioning_barrier_range_v1.json)保留
失败的基线障碍、种子 42/71/103 和全部三阶段。在同一 Release 构建中比较原版
OMPL、关闭自定义目标的包装器对照、自定义目标；每模式分别使用自动距离 `0`
和预选状态空间扩展距离 `0.4`，共 **18 次尝试**。模式顺序轮换；自动距离先开始
两组种子，调整距离先开始一组。

此前单拷贝失败转运日志约有 173 万次自定义状态代价计算、报告新状态 103 个、
自动距离 6.712660。这支持检验扩展距离，不是因果诊断。原生日志状态/重连计数
只是报告的计数，不是独立审计的图顶点。采集实际距离、精确/近似解、回调工作量
及三阶段/间隙结果。

## 固定控制与判定

障碍、模型、起点/终点、种子、碰撞分辨率 `0.001`、策略及默认设置不变；阶段
3 秒、任务 14 秒、采集 40 秒、工作进程 100 秒。每轮均禁用指标缓存和单拷贝。
前后核验源码、模型、安装产物及编译/对象/二进制哈希。无重试、回退、隐式中间点、
加预算或放宽碰撞。
[采集前软件检查](conditioning_barrier_range_v1-software.json)核验运行工具及回归，
不代表原生结果或正式版验收通过。

预声明描述性目标：调整距离的自定义模式至少 2/3 完成三阶段，至少 2/3 实测
最小间隙不低于 5 mm，且完整任务比自动距离模式至少多通过一次。全部失败保留
在分母，未进入阶段及失败轨迹指标保持缺失。失败搜索日志中的 `inf` 最终代价
保留为不可用，不能当作成功轨迹指标；原版/对照结果单独记录，不能给原版凭空
补自定义类型化报告。

通过也不代表固定候选完整抓取、物理成功、框架受控对照、干净复现或正式 v1.1.0
通过。不跨旧构建比较耗时，不合并数据，不修改旧缓存/算法负结果；后续调参必须
另建带日期的协议。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_conditioning_barrier_range.py \
  --output artifacts/runs/conditioning_barrier_range_v1_20261003
```
