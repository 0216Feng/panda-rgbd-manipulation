[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](physical_pose_trace.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](physical_pose_trace.zh-CN.md)

# 物理姿态诊断

Python/原生开发 smoke 的可选开关为 `--observe-physical-trace`。
现有 Gazebo 校验器将配置中的无消息头目标 `Pose` 桥接流记录为
`validator_physical_pose_trace.json`。它不发布位姿、不调用控制器、不改场景，
也不提供感知或控制输入。来源是仿真真值，不是 RGB-D 六维姿态。

每个保留样本记录原始位置/四元数浮点值，以及节点时钟、稳态和系统时钟的
**接收**时间。记录但不改变节点原 `use_sim_time`，Python/原生校验器的沉降
计时行为不变。桥接流的世界坐标假设明确披露；消息没有 header、frame 或
采集时间，不能将接收时间当作采集时间。最多 20 Hz、12000 个样本；无效样本
和容量丢弃明确记录，启用轨迹审计时会导致审计失败。
输出只创建新文件，在校验或退出时封存。

```bash
python3 scripts/analyze_physical_pose_trace.py \
  --trace artifacts/runs/NEW/python/validator_physical_pose_trace.json \
  --log artifacts/runs/NEW/python/trial_001.log \
  --output artifacts/runs/NEW/python/tilt_diagnostic.json
```

分析器报告第一次观测到超过 15 度的倾斜，以及此前最近的相关任务日志（若有）。
这只是接收/日志时间关联，不是精确碰撞时刻、碰撞因果或新的任务判定。
阶段日志缺失时不编造，不修改历史结果文件。
非有限或溢出的四元数现在由原有直立校验拒绝，不再可能被误判为直立。

## 集成预声明

源码干净提交且全量回归通过后，在
`artifacts/runs/shared_model_trace_20261009/captures/`
的新世界中各执行一次 Python/原生检查。
使用公共准入/几何/夹爪/接触策略、实测恢复和 `--observe-physical-trace`，不注入扰动。
复用历史快照 `afb98d009856030d322e87353d02d492fe6793a022a024a213ffdf1a09069519`，
不重新采集，旧失败保留。每个尝试仅执行一次，限时仍为 300/240 秒；
缺少终态证据时停止矩阵。

仅受保护的原生模式改用与活动 MoveIt 相同的 SRDF 配置生成方式。
精确模型字节校验不变，未启用准入时保留旧生成方式。
本诊断采集不修改运动算法、控制器波形或物理验收阈值。
只有物理/直立/回原位/正常退出、准入回放、完整轨迹与精确静态签名全部通过，
才可确认此前置条件通过。任务、物理和采集判定始终分开。

软件前置条件：2686 个 Python 加 272 个 C++，共 2958 个不同用例通过；
225 个定向用例和 15 个 CTest 包装项不额外计数。
首轮全量 2678 通过/5 失败的记录保留（可选退出路径与写死参数文本的测试断言）。
标定、机械臂时序/搜索/恢复预算、重复正式批次及全部
[v1.1.0 门槛](releases/v1.1.0-acceptance.zh-CN.md)仍为 OPEN。

完整对照现已两项通过，
初始模型/状态/静态场景在声明的实测范围内匹配。
两份轨迹均出现超过 21 度的暂态倾斜，虽最终直立放置，仍须保留此前倾倒失败，
检查物体相对夹爪的运动，再评价抓持稳定性。
