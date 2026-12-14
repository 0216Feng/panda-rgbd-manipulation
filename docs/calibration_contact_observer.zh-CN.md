[English](calibration_contact_observer.md) | [简体中文](calibration_contact_observer.zh-CN.md)

# 被动校准接触观测

此仿真诊断默认关闭，复用 Native 证据采集节点，只增加订阅，不发布控制/力矩命令，
不写规划场景或物体位姿。普通启动及资格判读器不会默认启用或接纳。
额外观测和序列化负载可能影响调度，因此不能用于无干预可靠性或跨框架耗时排名。

第一个新鲜、未应用模型的校准检查点开启固定两秒接收窗口：保留触发前最新的
位姿/关节/接触消息，再记录窗口内原始回调，不再按保留间隔抽稀。不修改世界中
30 Hz 位姿发布器，不制造采集时间戳，不因第二次事务延长窗口。每路最多 1024
包，总编码量最多 32 MiB，并限制消息层数和元素数。容量/格式错误会使重判失败，
不会静默截断后宣称采集成功。

原始 ROS 消息头、碰撞/刚体身份、接触位置、法向、深度及双侧 wrench 按原结构
保留。关节 effort 等不可用的非有限读数以 `nonfinite_float` 明确标记，不补零。
空 wrench 数组、空/未知坐标系保持原义；确认坐标系和力矩参考点含义前，不将
接触力矩求和或投影到世界坐标系。接收时刻接近不代表物理同时采样；best-effort
订阅也不能证明每条传感消息都送达或接收间隔内的连续响应。

独立能力探针冻结**一份新 RGB-D 来源和一项 Native 任务**，沿用 0.015 N*m 世界
Y 轴、50 ms 脉冲，不增加力矩或夹持力。来源用途、提交/运行时、实际 SDK/传感器、
受控快照、场景、物理/回零/清理检查及观测包重判均显式保留。它不是新的可靠性
分母，也不向已结束的自然/受控矩阵追加案例。

```bash
python3 scripts/run_calibration_contact_probe.py \
  --output-dir artifacts/runs/contact_probe
python3 scripts/run_calibration_contact_probe.py \
  --output-dir artifacts/runs/contact_probe --resume --execute
```

须源码提交且干净、运行时匹配。暂停信号让当前采集结束，在来源/任务边界停下；
恢复会重判已保存的判定，已记录失败不重试。目录存在但缺少持久化监督结果时，
须审计而非自动重跑。探针只报告原始力矩数组是否可用，不证明接触坐标系、世界系
传递力矩、刷新恢复、资格或正式版本验收。另见[响应分析](calibration_response_diagnostic.zh-CN.md)。
