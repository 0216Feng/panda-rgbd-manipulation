[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioning_callback_profile_v1.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioning_callback_profile_v1.zh-CN.md)

# 回调开销诊断 V1

[执行前软件检查](conditioning_callback_profile_v1-software.json)：911 项 pytest、
48 个 Google Test 用例及六个包装器通过，两个 ROS 包构建成功；这些检查不证明
原生诊断批次已运行。

执行更新：[六轮与 18 份类型化报告已归档](../../artifacts/baselines/m2_conditioning_callback_profile_v1_20261001/README.zh-CN.md)。
对照 3/3，自定义 1/3，两次回程失败；无证据故障，171 项绑定通过。打包时明确
重验类型化模式一致性；原观测及执行前软件数量保持不变。

2026-10-01 预声明，见[机器协议](conditioning_callback_profile_v1.json)。本研究接续
[90 轮负面结果](../../artifacts/baselines/m2_conditioning_ablation_v1_20261001/README.zh-CN.md)，
只诊断插桩后的开销，不宣称优化；原批次及阈值保持不变。

六轮：RRTstar、基准无障碍关节任务、关闭代价对照与自定义目标、种子 42/71/103。
交替模式顺序（对照先行两组，自定义先行一组）。每阶段 3 s、任务 14 s、捕获
40 s、工作进程 100 s，无重试、备选规划器、障碍改动或物理执行。运行前冻结源码
及安装产物。

类型化 schema 1 记录已完成回调计数及单调时钟累计耗时：状态转换与复制/更新、
Jacobian/SVD 指标计算，额外条件检查和目标代价回调，原生 context 求解墙钟时间、
独立轨迹审计时间。读计数前等待目标采样线程结束。上游碰撞检查保持不变；条件
检查时间只含额外判断。目标代价时间含搜索/简化，审计指标不计入搜索计数。
嵌套时间**不能相加**，多线程累计时间可超过墙钟时间；它不是 CPU 利用率或单独
SVD 时间。插桩自身也有开销，因此不能并入原 V1 批次。

保留六轮全部结果和每次管线调用报告，包括近似解与失败。必须核验源码/模型/
安装/输入对齐、有限非负时间、整数计数、指标次数等于条件检查加代价次数、关闭
目标时无目标活动、每次管线调用有一份报告。缺失、工作进程/原生故障或证据不
一致使整批诊断数据无效。规划正例仍须通过原有碰撞/连续性/精确解审计；规划
失败本身不使诊断数据无效。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_conditioning_profile.py \
  --output artifacts/runs/conditioning_callback_profile_v1
```

工具拒绝未提交源码或覆盖已有输出。报告逐调用及分模式计数/时间和全部失败；
低回调吞吐量只能提示优化方向，不能证明因果。单任务三个种子不关闭正式版门槛，
不证明普遍改善，也不替代受控物理回归。
